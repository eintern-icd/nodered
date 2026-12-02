/*
  NORVI X1 (CPU-ESPS3-X1) + X-RTD4  ->  Modbus TCP server

  The X1 reads the X-RTD4 over I2C and publishes the values as Modbus registers.
  Function codes 03 (holding) and 04 (input) both return the same register block.

  Modbus TCP: port 502, unit ID 1, addresses are 0-based.

  REGISTER MAP (all 16-bit, read-only)
  Addr  Content                         Scaling
  0-3   CH1..CH4 temperature (int16)    value / 10 = degC
  4-7   CH1..CH4 resistance (uint16)    value / 10 = ohm
  8-11  CH1..CH4 fault code (uint16)    0 = OK, anything else = channel invalid
  12    Heartbeat counter (uint16)      +1 every poll cycle, wraps at 65535

  Invalid markers (when fault <> 0):
    temperature = -32768 (0x8000), resistance = 65535 (0xFFFF)
  Fault code 65535 = X-RTD4 did not answer over I2C (comms failure).
*/
#include <Wire.h>
#include <SPI.h>
#include <Ethernet.h>

// ---------------- USER SETTINGS ----------------
#define MODBUS_PORT  502
#define UNIT_ID      1
#define USE_DHCP     true           // true = get IP from router, false = use the static IP below
IPAddress staticIp(192, 168, 1, 100);
IPAddress gatewayIp(192, 168, 1, 1);
IPAddress subnetMask(255, 255, 255, 0);
IPAddress dnsIp(192, 168, 1, 1);

#define RTD_ADDR     0x3F           // X-RTD4 I2C address (DIP all OFF)
#define RTD_TYPE     0              // 0 = PT100, 1 = PT1000 (match the DIP switch)
#define POLL_MS      1000           // how often the X-RTD4 is read
// -----------------------------------------------

// X1 pins
#define SDA_PIN  8
#define SCL_PIN  9
#define ETH_SCK  12
#define ETH_MISO 13
#define ETH_MOSI 11
#define ETH_CS   1
#define ETH_RST  2

// Register layout
#define REG_TEMP       0
#define REG_RES        4
#define REG_FAULT      8
#define REG_HEARTBEAT  12
#define REG_COUNT      13

uint16_t regs[REG_COUNT];
EthernetServer server(MODBUS_PORT);
uint32_t lastPoll = 0;

// ---------- X-RTD4 over I2C ----------
uint8_t crc8(const uint8_t *data, int len) {
  uint8_t crc = 0x00;
  while (len--) {
    uint8_t extract = *data++;
    for (uint8_t i = 8; i; i--) {
      uint8_t sum = (crc ^ extract) & 0x01;
      crc >>= 1;
      if (sum) crc ^= 0x8C;
      extract >>= 1;
    }
  }
  return crc;
}

void setInvalid(uint8_t ch, uint16_t faultCode) {   // ch = 1..4
  regs[REG_TEMP + ch - 1]  = 0x8000;
  regs[REG_RES + ch - 1]   = 0xFFFF;
  regs[REG_FAULT + ch - 1] = faultCode;
}

void readPair(uint8_t chA, uint8_t chB) {
  Wire.beginTransmission(RTD_ADDR);
  Wire.write(0x01);
  Wire.write(RTD_TYPE);
  Wire.write(chA);
  Wire.write(chB);
  if (Wire.endTransmission() != 0) {
    setInvalid(chA, 0xFFFF);
    setInvalid(chB, 0xFFFF);
    return;
  }
  delay(15);

  const uint8_t total = 24;
  if (Wire.requestFrom((uint8_t)RTD_ADDR, total) != total) {
    while (Wire.available()) Wire.read();
    setInvalid(chA, 0xFFFF);
    setInvalid(chB, 0xFFFF);
    return;
  }

  for (int idx = 0; idx < 2; idx++) {
    uint8_t want = (idx == 0) ? chA : chB;
    uint8_t buf[12];
    for (int i = 0; i < 12; i++) buf[i] = Wire.read();

    if (buf[0] != 0xAA || buf[1] != want || crc8(buf, 11) != buf[11]) {
      setInvalid(want, 0xFFFF);
      continue;
    }
    uint8_t fault = buf[10];
    if (fault != 0) {
      setInvalid(want, fault);
      continue;
    }
    float temp, res;
    memcpy(&temp, &buf[2], 4);
    memcpy(&res,  &buf[6], 4);

    long t = lroundf(temp * 10.0f);
    long r = lroundf(res * 10.0f);
    if (t < -32767) t = -32767;
    if (t >  32767) t =  32767;
    if (r < 0)      r = 0;
    if (r > 65534)  r = 65534;

    regs[REG_TEMP + want - 1]  = (uint16_t)(int16_t)t;
    regs[REG_RES + want - 1]   = (uint16_t)r;
    regs[REG_FAULT + want - 1] = 0;
  }
}

void pollModule() {
  readPair(1, 2);
  readPair(3, 4);
  regs[REG_HEARTBEAT]++;
}

void printStatus() {
  Serial.print("HB ");
  Serial.print(regs[REG_HEARTBEAT]);
  for (int ch = 0; ch < 4; ch++) {
    Serial.print(" | CH");
    Serial.print(ch + 1);
    Serial.print(" ");
    if (regs[REG_FAULT + ch] == 0) {
      Serial.print((int16_t)regs[REG_TEMP + ch] / 10.0f, 1);
      Serial.print("C");
    } else {
      Serial.print("FAULT ");
      Serial.print(regs[REG_FAULT + ch]);
    }
  }
  Serial.println();
}

// ---------- Modbus TCP ----------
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
  if (unit != UNIT_ID && unit != 0xFF) return;          // not for us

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

// ---------- Ethernet ----------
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
  mac[0] = 0x02;                                   // locally administered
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
  Serial.begin(115200);
  delay(2000);
  Serial.println("NORVI X1 + X-RTD4 Modbus TCP server");

  Wire.begin(SDA_PIN, SCL_PIN);
  for (int i = 0; i < REG_COUNT; i++) regs[i] = 0;
  for (uint8_t ch = 1; ch <= 4; ch++) setInvalid(ch, 0xFFFF);

  startEthernet();
  server.begin();

  Serial.print("Modbus TCP server at ");
  Serial.print(Ethernet.localIP());
  Serial.print(":");
  Serial.print(MODBUS_PORT);
  Serial.print("  unit ID ");
  Serial.println(UNIT_ID);

  pollModule();
}

void loop() {
  Ethernet.maintain();

  EthernetClient client = server.available();
  if (client) handleRequest(client);

  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();
    pollModule();
    printStatus();
  }
}