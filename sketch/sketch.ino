/*
  NORVI X1 (CPU-ESPS3-X1) + X-TC4 -> Modbus TCP server
  Port 502, unit ID 1, function codes 03 and 04, addresses are 0-based.

  Addr  Content                       Scaling
  0-3   CH1..CH4 temperature (int16)  /10 = degC
  4-7   CH1..CH4 fault code (uint16)  0 = OK, 65535 = X-TC4 not answering or bad reply
  8     Heartbeat (uint16)            +1 every poll cycle
  Invalid channel: temperature = -32768 (0x8000)
*/
#include <Wire.h>
#include <SPI.h>
#include <Ethernet.h>

// ---- User settings ----
#define MODBUS_PORT  502
#define UNIT_ID      1
#define USE_DHCP     true           // false = use the static IP below
IPAddress staticIp(192, 168, 1, 100);
IPAddress gatewayIp(192, 168, 1, 1);
IPAddress subnetMask(255, 255, 255, 0);
IPAddress dnsIp(192, 168, 1, 1);

#define TC_ADDR      0x18           // X-TC4 I2C address (DIP all OFF)
#define TC_CHUNK     1              // channels requested per I2C read (1 = safest; the guide does not state the limit)
#define SHOW_RAW     false          // true = print the raw bytes of every channel (for troubleshooting)
#define POLL_MS      1000
// -----------------------

// X1 pins
#define SDA_PIN  8
#define SCL_PIN  9
#define ETH_SCK  12
#define ETH_MISO 13
#define ETH_MOSI 11
#define ETH_CS   1
#define ETH_RST  2

#define REG_TEMP       0
#define REG_FAULT      4
#define REG_HEARTBEAT  8
#define REG_COUNT      9

uint16_t regs[REG_COUNT];
EthernetServer server(MODBUS_PORT);
uint32_t lastPoll = 0;

// ---- X-TC4 over I2C ----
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
  regs[REG_FAULT + ch - 1] = faultCode;
}

// Reads 'count' channels starting at channel 'first'. Reply: 8 bytes per channel:
// [0] header, [1] channel, [2..5] temperature (float), [6] fault, [7] CRC-8 of bytes 0..6
void readChunk(uint8_t first, uint8_t count) {
  Wire.beginTransmission(TC_ADDR);
  Wire.write(0x01);                                  // command: read channels
  for (uint8_t i = 0; i < count; i++) Wire.write((uint8_t)(first + i));
  if (Wire.endTransmission() != 0) {
    for (uint8_t i = 0; i < count; i++) setInvalid(first + i, 0xFFFF);
    return;
  }
  delay(15);

  const uint8_t total = count * 8;
  if (Wire.requestFrom((uint8_t)TC_ADDR, total) != total) {
    while (Wire.available()) Wire.read();
    for (uint8_t i = 0; i < count; i++) setInvalid(first + i, 0xFFFF);
    return;
  }

  for (uint8_t idx = 0; idx < count; idx++) {
    uint8_t want = first + idx;
    uint8_t buf[8];
    for (int i = 0; i < 8; i++) buf[i] = Wire.read();

    if (SHOW_RAW) {
      Serial.print("RAW CH");
      Serial.print(want);
      Serial.print(":");
      for (int i = 0; i < 8; i++) {
        Serial.print(" ");
        if (buf[i] < 16) Serial.print("0");
        Serial.print(buf[i], HEX);
      }
      Serial.println();
    }

    if (buf[1] != want || crc8(buf, 7) != buf[7]) {
      setInvalid(want, 0xFFFF);
      continue;
    }
    uint8_t fault = buf[6];
    if (fault != 0) {
      setInvalid(want, fault);
      continue;
    }
    float temp;
    memcpy(&temp, &buf[2], 4);
    if (isnan(temp) || temp < -1000.0f || temp > 2000.0f) {
      setInvalid(want, 0xFFFF);
      continue;
    }

    long t = lroundf(temp * 10.0f);
    if (t < -32767) t = -32767;
    if (t >  32767) t =  32767;

    regs[REG_TEMP + want - 1]  = (uint16_t)(int16_t)t;
    regs[REG_FAULT + want - 1] = 0;
  }
}

void pollModule() {
  for (uint8_t ch = 1; ch <= 4; ch += TC_CHUNK) {
    uint8_t n = TC_CHUNK;
    if (ch + n - 1 > 4) n = 4 - ch + 1;
    readChunk(ch, n);
  }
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
  Serial.begin(115200);
  delay(2000);
  Serial.println("NORVI X1 + X-TC4 Modbus TCP server");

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