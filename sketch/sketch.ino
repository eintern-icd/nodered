/*
  NORVI X1 (CPU-ESPS3-X1) + X-R8 -> Modbus TCP server
  Port 502, unit ID 1, addresses are 0-based.
  Read:  function codes 03 and 04 (same block)
  Write: function code 06 (single register) and 16 (multiple registers)

  Addr   Content                 Access      Notes
  0-7    Relay 1..8 state        read/write  1 = relay ON (COM-NO contact closed), 0 = OFF (contact open)
  8      Relay bitmask           read/write  bit0 = relay 1 ... bit7 = relay 8 (value 0-255)
  9      Heartbeat               read only   +1 every poll cycle
  10     X-R8 module status      read only   1 = PCA9538 answers on I2C and holds the expected setup, 0 = not answering

  The X-R8 is switched through a PCA9538 I2C expander (SDA = IO8, SCL = IO9, reset = IO21).
  I2C address: 0x73 (DIP 1 and 2 OFF, default), 0x72, 0x71, 0x70 (user guide and datasheet agree). DIP 3 and 4 are
  not used. The sketch only talks to R8_ADDR. It does NOT scan 0x70-0x73: other modules on the same bus use the same
  expander family and range, and writing to the wrong module could switch its outputs. It also never writes to 0x75
  (the PCA9539 on the CPU side of the expansion port). If you change the DIP switches, change R8_ADDR.
  Relay n is PCA9538 output bit n-1 (IO0..IO7), the same as the X-R4 (confirmed on hardware for relays 1-4 there).
  NOT yet checked on hardware for the X-R8: relays 5-8. The user guide's test sketch numbers the relays 1..8 through a
  library whose bit numbering is not documented. If a wrong relay switches, change RELAY_BIT below.
  Relay ON = bit HIGH (user guide test sketch: digitalWrite HIGH switches the relay on, as on the X-R4).
  The module has no contact feedback. The state registers show what the X1 has commanded and read back from the
  PCA9538, not whether the contact is really closed. Use the module LEDs and a meter for that.
  A failed I2C write is answered with Modbus exception 4 and the registers are not changed.
  Arduino IDE: USB CDC On Boot "Enabled", Flash Size 16MB, PSRAM "QSPI PSRAM" (as in the X-R8 user guide).
  Build note: Ethernet library 2.0.2 does not implement Server::begin(uint16_t), which the ESP32 core (2.0.x)
  declares as pure virtual. ModbusServer below adds it, so no library patch is needed.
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

#define R8_ADDR         0x73        // X-R8 I2C address: 0x73 (DIP 1,2 OFF), 0x72, 0x71, 0x70. Only this address is used
#define COMM_TIMEOUT_MS 0           // 0 = off. Otherwise all relays switch OFF if no Modbus request arrives for this long
#define POLL_MS         1000        // heartbeat, I2C check and Serial print period
// -----------------------

// X1 pins
#define SDA_PIN  8
#define SCL_PIN  9
#define PCA_RST  21                 // PCA9538 reset, active low
const uint8_t RELAY_BIT[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };   // PCA9538 output bit of relay 1..8 (relays 1-4 confirmed on the X-R4, 5-8 not yet checked)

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

#define NUM_OUT        8
#define REG_STATE      0
#define REG_MASK       8
#define REG_HEARTBEAT  9
#define REG_MODULE     10
#define REG_COUNT      11
#define REG_WRITABLE   9            // registers 0-8 can be written

// Wrapper so the sketch compiles with Ethernet 2.0.2 + ESP32 core 2.0.x
class ModbusServer : public EthernetServer {
public:
  ModbusServer(uint16_t port) : EthernetServer(port) {}
  void begin(uint16_t port = 0) { (void)port; EthernetServer::begin(); }
};

uint16_t regs[REG_COUNT];
ModbusServer server(MODBUS_PORT);
uint32_t lastPoll = 0;
uint32_t lastRequest = 0;
const uint8_t r8Addr = R8_ADDR;

// ---- X-R8 over I2C (PCA9538) ----
bool pcaWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(r8Addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool pcaRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(r8Addr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)r8Addr, (uint8_t)1) != 1) {
    while (Wire.available()) Wire.read();
    return false;
  }
  val = Wire.read();
  return true;
}

// PCA9538 output byte for a set of relay states (state registers 0-7)
uint8_t outputByte(const uint16_t *st) {
  uint8_t b = 0;
  for (int i = 0; i < NUM_OUT; i++) if (st[i]) b |= (1 << RELAY_BIT[i]);
  return b;
}

// Make the module match the given states. Output register first, then direction,
// so no relay switches while the pins are still inputs.
bool pcaSetup(const uint16_t *st) {
  return pcaWrite(PCA_REG_OUTPUT, outputByte(st)) &&
         pcaWrite(PCA_REG_POLARITY, 0x00) &&
         pcaWrite(PCA_REG_CONFIG, 0x00);
}

bool moduleAnswers() {
  Wire.beginTransmission(r8Addr);
  return Wire.endTransmission() == 0;
}

// Drive the relays from the state registers. Returns false if the module did not accept it.
bool applyOutputs() {
  bool ok = pcaWrite(PCA_REG_OUTPUT, outputByte(&regs[REG_STATE]));
  if (!ok) regs[REG_MODULE] = 0;
  return ok;
}

void allOff() {
  for (int i = 0; i < REG_WRITABLE; i++) regs[i] = 0;
  applyOutputs();
}

// Once per poll cycle: is the module there and still set up as outputs with the expected pattern?
// If it was reset (for example a power dip) or plugged in late, set it up again from the state registers.
void checkModule() {
  uint8_t cfg = 0xFF, out = 0xFF;
  bool ok = pcaRead(PCA_REG_CONFIG, cfg) && pcaRead(PCA_REG_OUTPUT, out);
  if (!ok && moduleAnswers()) {
    Serial.print("X-R8 found at 0x");
    Serial.println(r8Addr, HEX);
    ok = pcaSetup(&regs[REG_STATE]);
  } else if (ok && (cfg != 0x00 || out != outputByte(&regs[REG_STATE]))) {
    Serial.println("X-R8 setup lost, setting it up again");
    ok = pcaSetup(&regs[REG_STATE]);
  }
  regs[REG_MODULE] = ok ? 1 : 0;
}

void rebuildMask() {
  uint16_t mask = 0;
  for (int i = 0; i < NUM_OUT; i++) if (regs[REG_STATE + i]) mask |= 1 << i;
  regs[REG_MASK] = mask;
}

// Check a value for a register. Returns false if it is not allowed.
bool valueOk(uint16_t addr, uint16_t value) {
  if (addr < REG_MASK)  return value <= 1;
  if (addr == REG_MASK) return value <= 255;
  return false;
}

// Store a value (already checked) in a register
void storeValue(uint16_t addr, uint16_t value) {
  if (addr == REG_MASK) {
    for (int i = 0; i < NUM_OUT; i++) regs[REG_STATE + i] = (value >> i) & 1;
  } else {
    regs[addr] = value;
  }
  rebuildMask();
}

void printStatus() {
  Serial.print("HB ");
  Serial.print(regs[REG_HEARTBEAT]);
  for (int i = 0; i < NUM_OUT; i++) {
    Serial.print(" | R");
    Serial.print(i + 1);
    Serial.print(" ");
    Serial.print(regs[REG_STATE + i] ? "ON " : "OFF");
  }
  Serial.print(" | X-R8 ");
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

  lastRequest = millis();

  // ---- Read holding / input registers ----
  if (fc == 0x03 || fc == 0x04) {
    if (len != 6)                 { sendException(c, req, 0x03); return; }
    uint16_t addr = (req[8] << 8) | req[9];
    uint16_t qty  = (req[10] << 8) | req[11];
    if (qty < 1 || qty > 125)     { sendException(c, req, 0x03); return; }
    if (addr + qty > REG_COUNT)   { sendException(c, req, 0x02); return; }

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
    return;
  }

  // ---- Write single register (06) ----
  if (fc == 0x06) {
    if (len != 6)                    { sendException(c, req, 0x03); return; }
    uint16_t addr  = (req[8] << 8) | req[9];
    uint16_t value = (req[10] << 8) | req[11];
    if (addr >= REG_WRITABLE)        { sendException(c, req, 0x02); return; }
    if (!valueOk(addr, value))       { sendException(c, req, 0x03); return; }
    uint16_t saved[REG_WRITABLE];
    memcpy(saved, regs, sizeof(saved));
    storeValue(addr, value);
    if (!applyOutputs()) {           // the module did not accept it: undo and report
      memcpy(regs, saved, sizeof(saved));
      sendException(c, req, 0x04);
      return;
    }
    c.write(req, 12);                // the response echoes the request
    return;
  }

  // ---- Write multiple registers (16) ----
  if (fc == 0x10) {
    if (len < 8)                     { sendException(c, req, 0x03); return; }
    uint16_t addr = (req[8] << 8) | req[9];
    uint16_t qty  = (req[10] << 8) | req[11];
    uint8_t  bc   = req[12];
    if (qty < 1 || qty > 123 || bc != 2 * qty || len != 7 + bc) { sendException(c, req, 0x03); return; }
    if (addr + qty > REG_WRITABLE)   { sendException(c, req, 0x02); return; }
    for (uint16_t i = 0; i < qty; i++) {                 // check everything first, then write
      uint16_t v = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
      if (!valueOk(addr + i, v))     { sendException(c, req, 0x03); return; }
    }
    uint16_t saved[REG_WRITABLE];
    memcpy(saved, regs, sizeof(saved));
    for (uint16_t i = 0; i < qty; i++) {
      uint16_t v = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
      storeValue(addr + i, v);
    }
    if (!applyOutputs()) {           // the module did not accept it: undo and report
      memcpy(regs, saved, sizeof(saved));
      sendException(c, req, 0x04);
      return;
    }
    uint8_t r[12] = { req[0], req[1], 0, 0, 0, 6, req[6], 0x10, req[8], req[9], req[10], req[11] };
    c.write(r, 12);
    return;
  }

  sendException(c, req, 0x01);       // function code not supported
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
  // Relays first, and OFF, so nothing switches on while the X1 boots
  for (int i = 0; i < REG_COUNT; i++) regs[i] = 0;
  pinMode(PCA_RST, OUTPUT);
  digitalWrite(PCA_RST, LOW);        // reset the PCA9538, then release it
  delay(10);
  digitalWrite(PCA_RST, HIGH);
  delay(10);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(50);               // a missing module must not block the loop
  regs[REG_MODULE] = pcaSetup(&regs[REG_STATE]) ? 1 : 0;

  Serial.begin(115200);
  delay(2000);
  Serial.println("NORVI X1 + X-R8 Modbus TCP server");
  Serial.print("X-R8 at I2C 0x");
  Serial.print(r8Addr, HEX);
  Serial.println(regs[REG_MODULE] ? ": found" : ": NOT FOUND (check the module, the DIP address and R8_ADDR)");

  startEthernet();
  server.begin();

  Serial.print("Modbus TCP server at ");
  Serial.print(Ethernet.localIP());
  Serial.print(":");
  Serial.print(MODBUS_PORT);
  Serial.print("  unit ID ");
  Serial.println(UNIT_ID);

  lastRequest = millis();
}

void loop() {
  Ethernet.maintain();

  EthernetClient client = server.available();
  if (client) handleRequest(client);

  if (COMM_TIMEOUT_MS > 0 && regs[REG_MASK] != 0 && millis() - lastRequest > COMM_TIMEOUT_MS) {
    allOff();                        // no Modbus traffic: fail safe
    Serial.println("Modbus timeout: all relays OFF");
  }

  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();
    regs[REG_HEARTBEAT]++;
    checkModule();
    printStatus();
  }
}