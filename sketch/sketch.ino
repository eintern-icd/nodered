/*
  NORVI X1 (CPU-ESPS3-X1) + X-DA8 -> Modbus TCP server
  Port 502, unit ID 1, function codes 03 and 04 (read only), addresses are 0-based.

  Addr   Content                 Notes
  0-7    AC1..AC8 state          1 = ON (AC voltage present), 0 = OFF
  8      Input bitmask           bit0 = AC1 ... bit7 = AC8 (value 0-255)
  9      Heartbeat               +1 every poll cycle
  10     X-DA8 module status     1 = PCA9538 answers on I2C and holds the expected setup, 0 = not answering
                                 (while 0, registers 0-8 are 0)

  The X-DA8 reads eight 110/230 V AC inputs (opto-isolated) through a PCA9538 I2C expander
  (SDA = IO8, SCL = IO9, reset = IO21). Input n is PCA9538 bit n-1 (IO0..IO7), taken from the block diagram
  and the user guide's test sketch (it reads channels 1..8 through a library whose bit numbering is not documented).
  NOT yet checked on hardware: the bit order, and the level that means "AC present" (INPUT_ACTIVE_LEVEL).
  The Serial Monitor prints the raw PCA9538 input byte as RAW 0xNN to help check both.

  I2C address: DIP 1 / DIP 2 select 0x73 (both OFF), 0x72, 0x71, 0x70 (DIP 3 and 4 are not used). The sketch tries
  DA8_ADDR first and then scans 0x70-0x73. It never touches 0x75 (the PCA9539 on the CPU side of the expansion port).
  The sketch drives ONE PCA9538 module. Do not put an X-Q8 or X-R4 on the same address: it would be set up as inputs.

  AC signal handling: an AC input behind an opto-coupler gives a pulse train at line frequency, not a steady level.
  A single read can therefore hit a gap. The sketch reads the expander every SAMPLE_MS and reports an input as ON if it
  was active at least once in the last WINDOW_MS (default 100 ms, several 50/60 Hz cycles). An input therefore turns
  OFF about WINDOW_MS after the AC signal is removed.

  The module only senses the presence of AC voltage. It cannot measure the voltage, and it does not tell 110 V from 230 V.
  WARNING: the inputs carry mains voltage. Isolate the AC circuit before wiring.
  Arduino IDE: USB CDC On Boot "Enabled", Flash Size 16MB, PSRAM "QSPI PSRAM" (as in the X-DA8 user guide).
*/
#include <SPI.h>
#include <Ethernet.h>
#include <Wire.h>

// ---- User settings ----
#define MODBUS_PORT  502
#define UNIT_ID      1
#define USE_DHCP     true           // false = use the static IP below
IPAddress staticIp(192, 168, 1, 100);
IPAddress gatewayIp(192, 168, 1, 1);
IPAddress subnetMask(255, 255, 255, 0);
IPAddress dnsIp(192, 168, 1, 1);

#define DA8_ADDR            0x73    // X-DA8 I2C address tried first: 0x73 (DIP 1,2 OFF), 0x72, 0x71, 0x70 (0x70-0x73 are scanned)
#define INPUT_ACTIVE_LEVEL  0       // PCA9538 bit value when AC is present (0 = LOW, 1 = HIGH). Not yet checked on hardware
#define SAMPLE_MS           1       // expander read period
#define WINDOW_MS           100     // an input is ON if it was active at least once in this time
#define POLL_MS             1000    // heartbeat, I2C check and Serial print period
// -----------------------

// X1 pins
#define SDA_PIN  8
#define SCL_PIN  9
#define PCA_RST  21                 // PCA9538 reset, active low
const uint8_t IN_BIT[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };   // PCA9538 bit of AC1..AC8 (assumed, not yet checked on hardware)

// PCA9538 registers
#define PCA_REG_INPUT   0x00
#define PCA_REG_OUTPUT  0x01
#define PCA_REG_POLARITY 0x02
#define PCA_REG_CONFIG  0x03        // 0 = output, 1 = input
#define ETH_SCK  12
#define ETH_MISO 13
#define ETH_MOSI 11
#define ETH_CS   1
#define ETH_RST  2

#define NUM_IN         8
#define REG_STATE      0
#define REG_MASK       8
#define REG_HEARTBEAT  9
#define REG_MODULE     10
#define REG_COUNT      11

uint16_t regs[REG_COUNT];
EthernetServer server(MODBUS_PORT);
uint32_t lastPoll = 0;
uint32_t lastSample = 0;
uint32_t windowStart = 0;
uint8_t  seenActive = 0;            // bits seen active during the current window (PCA bit order)
bool     readOkInWindow = false;
uint8_t  lastRaw = 0xFF;            // last raw PCA9538 input byte, for the Serial Monitor
uint8_t  da8Addr = DA8_ADDR;        // address actually in use (set by findModule)
bool     moduleOk = false;

// ---- X-DA8 over I2C (PCA9538) ----
bool pcaWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(da8Addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool pcaRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(da8Addr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)da8Addr, (uint8_t)1) != 1) {
    while (Wire.available()) Wire.read();
    return false;
  }
  val = Wire.read();
  return true;
}

// All eight pins are inputs, no polarity inversion
bool pcaSetup() {
  return pcaWrite(PCA_REG_POLARITY, 0x00) && pcaWrite(PCA_REG_CONFIG, 0xFF);
}

// Look for the X-DA8: DA8_ADDR first, then 0x70-0x73 (never 0x75, that is the CPU's PCA9539)
bool findModule() {
  uint8_t list[5] = { DA8_ADDR, 0x73, 0x72, 0x71, 0x70 };
  for (int i = 0; i < 5; i++) {
    Wire.beginTransmission(list[i]);
    if (Wire.endTransmission() == 0) { da8Addr = list[i]; return true; }
  }
  return false;
}

// Called every SAMPLE_MS: read the expander and remember which inputs were active
void sampleInputs() {
  uint8_t v;
  if (pcaRead(PCA_REG_INPUT, v)) {
    lastRaw = v;
    seenActive |= (INPUT_ACTIVE_LEVEL ? v : (uint8_t)~v);
    readOkInWindow = true;
  }
}

// Called at the end of every window: publish the states
void closeWindow() {
  uint16_t mask = 0;
  if (readOkInWindow) {
    for (int i = 0; i < NUM_IN; i++) {
      uint16_t on = (seenActive >> IN_BIT[i]) & 1;
      regs[REG_STATE + i] = on;
      mask |= on << i;
    }
    regs[REG_MASK] = mask;
  } else {
    for (int i = 0; i < NUM_IN; i++) regs[REG_STATE + i] = 0;
    regs[REG_MASK] = 0;
    moduleOk = false;
    regs[REG_MODULE] = 0;
  }
  seenActive = 0;
  readOkInWindow = false;
}

// Once per poll cycle: is the module there and still configured as inputs?
// If it was reset (for example a power dip) or is not found, find it and set it up again.
void checkModule() {
  uint8_t cfg = 0;
  bool ok = pcaRead(PCA_REG_CONFIG, cfg);
  if (!ok && findModule()) {
    Serial.print("X-DA8 found at 0x");
    Serial.println(da8Addr, HEX);
    ok = pcaSetup();
  } else if (ok && cfg != 0xFF) {
    Serial.println("X-DA8 setup lost, setting it up again");
    ok = pcaSetup();
  }
  moduleOk = ok;
  regs[REG_MODULE] = ok ? 1 : 0;
}

void printStatus() {
  Serial.print("HB ");
  Serial.print(regs[REG_HEARTBEAT]);
  for (int i = 0; i < NUM_IN; i++) {
    Serial.print(" | AC");
    Serial.print(i + 1);
    Serial.print(" ");
    Serial.print(regs[REG_STATE + i] ? "ON " : "OFF");
  }
  Serial.print(" | RAW 0x");
  if (lastRaw < 16) Serial.print("0");
  Serial.print(lastRaw, HEX);
  Serial.print(" | X-DA8 ");
  Serial.println(regs[REG_MODULE] ? "OK" : "NOT RESPONDING");
}

// ---- Modbus TCP ----
bool readExact(EthernetClient &c, uint8_t *buf, size_t n, uint32_t timeoutMs) {
  uint32_t start = millis();
  size_t got = 0;
  while (got < n) {
    if (c.available()) {
      buf[got++] = (uint8_t)c.read();
    } else if (!c.connected() || millis() - start > timeoutMs) {
      return false;
    }
  }
  return true;
}

void sendException(EthernetClient &c, const uint8_t *req, uint8_t code) {
  uint8_t r[9] = { req[0], req[1], 0, 0, 0, 3, req[6], (uint8_t)(req[7] | 0x80), code };
  c.write(r, 9);
}

void handleRequest(EthernetClient &c) {
  uint8_t req[262];
  if (!readExact(c, req, 7, 100)) { c.stop(); return; }

  uint16_t protoId = (req[2] << 8) | req[3];
  uint16_t len     = (req[4] << 8) | req[5];
  if (protoId != 0 || len < 2 || len > 255) { c.stop(); return; }
  if (!readExact(c, req + 7, len - 1, 100)) { c.stop(); return; }

  uint8_t unit = req[6];
  uint8_t fc   = req[7];
  if (unit != UNIT_ID && unit != 0xFF) return;

  if (fc != 0x03 && fc != 0x04) { sendException(c, req, 0x01); return; }
  if (len != 6)                 { sendException(c, req, 0x03); return; }

  uint16_t addr = (req[8] << 8) | req[9];
  uint16_t qty  = (req[10] << 8) | req[11];
  if (qty < 1 || qty > 125)      { sendException(c, req, 0x03); return; }
  if (addr + qty > REG_COUNT)    { sendException(c, req, 0x02); return; }

  uint8_t resp[9 + 2 * 125];
  uint16_t rlen = 3 + 2 * qty;
  resp[0] = req[0]; resp[1] = req[1];
  resp[2] = 0;      resp[3] = 0;
  resp[4] = rlen >> 8; resp[5] = rlen & 0xFF;
  resp[6] = req[6]; resp[7] = fc; resp[8] = 2 * qty;
  for (uint16_t i = 0; i < qty; i++) {
    resp[9 + 2 * i]  = regs[addr + i] >> 8;
    resp[10 + 2 * i] = regs[addr + i] & 0xFF;
  }
  c.write(resp, 9 + 2 * qty);
}

// ---- Ethernet ----
void startEthernet() {
  SPI.begin(ETH_SCK, ETH_MISO, ETH_MOSI, ETH_CS);
  pinMode(ETH_RST, OUTPUT);
  digitalWrite(ETH_RST, LOW);
  delay(50);
  digitalWrite(ETH_RST, HIGH);
  delay(300);
  Ethernet.init(ETH_CS);

  uint8_t mac[6];
  uint64_t id = ESP.getEfuseMac();
  mac[0] = 0x02;
  for (int i = 1; i < 6; i++) mac[i] = (id >> (8 * (i - 1))) & 0xFF;

  bool ok = false;
  if (USE_DHCP) {
    Serial.println("Starting Ethernet with DHCP...");
    ok = (Ethernet.begin(mac, 10000) != 0);
    if (!ok) Serial.println("DHCP failed, falling back to static IP");
  }
  if (!ok) Ethernet.begin(mac, staticIp, dnsIp, gatewayIp, subnetMask);

  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    Serial.println("ERROR: Ethernet chip not found");
  }
  if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println("WARNING: Ethernet cable not connected");
  }
}

void setup() {
  for (int i = 0; i < REG_COUNT; i++) regs[i] = 0;
  pinMode(PCA_RST, OUTPUT);
  digitalWrite(PCA_RST, LOW);        // reset the PCA9538, then release it
  delay(10);
  digitalWrite(PCA_RST, HIGH);
  delay(10);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);             // fast reads for the AC sampling
  Wire.setTimeOut(50);               // a missing module must not block the loop

  Serial.begin(115200);
  delay(2000);
  Serial.println("NORVI X1 + X-DA8 Modbus TCP server");

  bool found = findModule();
  moduleOk = found && pcaSetup();
  regs[REG_MODULE] = moduleOk ? 1 : 0;
  if (moduleOk) {
    Serial.print("X-DA8 at I2C 0x");
    Serial.print(da8Addr, HEX);
    Serial.println(": found");
  } else {
    Serial.println("X-DA8: NOT FOUND on 0x70-0x73 (check the module, the DIP switches and DA8_ADDR)");
  }

  startEthernet();
  server.begin();

  Serial.print("Modbus TCP server at ");
  Serial.print(Ethernet.localIP());
  Serial.print(":");
  Serial.print(MODBUS_PORT);
  Serial.print("  unit ID ");
  Serial.println(UNIT_ID);

  windowStart = lastSample = millis();
}

void loop() {
  Ethernet.maintain();

  EthernetClient client = server.available();
  if (client) handleRequest(client);

  if (millis() - lastSample >= SAMPLE_MS) {
    lastSample = millis();
    if (moduleOk) sampleInputs();
  }

  if (millis() - windowStart >= WINDOW_MS) {
    windowStart = millis();
    if (moduleOk) closeWindow();
  }

  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();
    regs[REG_HEARTBEAT]++;
    checkModule();
    if (!moduleOk) closeWindow();    // publish zeros while the module is missing
    printStatus();
  }
}