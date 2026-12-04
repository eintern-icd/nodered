/*
  NORVI X1 (CPU-ESPS3-X1) + X-AQ4 -> Modbus TCP server
  Port 502, unit ID 1, function codes 03/04 (read), 06 and 16 (write), addresses are 0-based.
  Based on NORVI's working AQ4 master sketch. Needs the AQ4 slave firmware that has registers 25..33
  (enable mask and ON values). All four channels are 0-10 V outputs by default (see CURRENT_CHANNELS).

  Addr  Content                                       Access
  0-1   CH1, CH2 output value, 0.01 V   (0..1000)     read/write   (0.01 mA, 400..2000, for a channel set to 4-20 mA)
  2-3   CH3, CH4 output value, 0.01 V   (0..1000)     read/write   (0.01 mA, 400..2000, for a channel set to 4-20 mA)
  4     Enable mask, bit n = CH(n+1) ON (0..15)       read/write   (a channel that is OFF is high impedance)
  5     Heartbeat, +1 every second                    read
  6     Module status: 0 not answering, 1 OK, 2 fail-safe (communication), 3 hardware fault   read
  7     Channels really outputting (mask)             read
  8     Hardware alert bits (latched)                 read

  All channels start OFF. The slave goes to fail-safe if its registers are not read every second,
  so the X1 reads them once per second and asks the slave to recover after a fault.
*/
#include <Wire.h>
#include <SPI.h>
#include <Ethernet.h>

// ---- User settings ----
#define MODBUS_PORT      502
#define UNIT_ID          1
#define USE_DHCP         true       // false = use the static IP below
IPAddress staticIp(192, 168, 1, 100);
IPAddress gatewayIp(192, 168, 1, 1);
IPAddress subnetMask(255, 255, 255, 0);
IPAddress dnsIp(192, 168, 1, 1);

#define AQ4_ADDR         0x5F       // X-AQ4 I2C address, must match the DIP switches (0x50-0x5F)
#define CURRENT_CHANNELS 0x00       // bit n = CH(n+1) is a 4-20 mA output. 0x00 = all four are 0-10 V, 0x0C = CH3/CH4 are 4-20 mA
#define AQ4_DUMP         1          // 1 = print the module registers 1..24 (hex) every second, to compare with NORVI's sketch. 0 = off
#define DHCP_WAIT_MS     15000UL    // how long to wait for the router to give an IP before using the static IP (the module heartbeat keeps running)
#define COMM_TIMEOUT_MS  0          // above 0: all channels are switched OFF if no Modbus request arrives for this long
// -----------------------

#define HEARTBEAT_MS     1000UL
#define HW_RETRY_MS      10000UL
#define I2C_TIMEOUT_MS   50
#define FAILSAFE_MODE    0xA0       // fail-safe setting from NORVI's sketch (CH1/2 zero DAC, CH3/4 high impedance)
#define RECOVERY_CMD     0xA5

// X1 pins
#define SDA_PIN   8
#define SCL_PIN   9
#define ETH_SCK   12
#define ETH_MISO  13
#define ETH_MOSI  11
#define ETH_CS    1
#define ETH_RST   2
#define PORT_RST  38
#define SD_CS     42
#define TFT_CS    45

// Register layout
#define REG_VALUE      0            // 0-3
#define REG_ENABLE     4
#define REG_HEARTBEAT  5
#define REG_STATUS     6
#define REG_ACTIVE     7
#define REG_LATCH      8
#define REG_COUNT      9
#define REG_WRITABLE   5

bool isCurrent(int ch) { return (CURRENT_CHANNELS >> ch) & 1; }

uint16_t regs[REG_COUNT];
EthernetServer server(MODBUS_PORT);
uint32_t lastHeartbeat = 0, lastRecovery = 0, lastRequest = 0;
uint8_t hbFail = 0;
bool ethStarted = false;
bool configured = false;            // the start-up configuration reached the module

// ---- X-AQ4 over I2C ----
bool writeRegisters(uint8_t startReg, const uint8_t *data, size_t len) {
  Wire.beginTransmission(AQ4_ADDR);
  Wire.write(startReg);
  for (size_t i = 0; i < len; i++) Wire.write(data[i]);
  uint8_t err = Wire.endTransmission(true);
  if (err != 0) {
    Serial.printf("AQ4 I2C write failed reg=%u err=%u\n", startReg, err);
    return false;
  }
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) { return writeRegisters(reg, &value, 1); }

bool readSlave(uint8_t *dst, size_t len) {
  size_t got = Wire.requestFrom((uint8_t)AQ4_ADDR, (uint8_t)len, (uint8_t)true);
  if (got != len) {
    while (Wire.available()) (void)Wire.read();
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    if (!Wire.available()) return false;
    dst[i] = (uint8_t)Wire.read();
  }
  return true;
}

// Value in 0.01 V / 0.01 mA -> 13-bit DAC code (8191 = 11 V or 25 mA). Current outputs are limited to 4-20 mA.
uint16_t codeFor(int ch, uint16_t hundredths) {
  float value = hundredths / 100.0f;
  bool current = isCurrent(ch);
  if (current) {
    if (value < 4.0f)  value = 4.0f;
    if (value > 20.0f) value = 20.0f;
  }
  float code = value / (current ? 25.0f : 11.0f) * 8191.0f;
  if (code < 0) code = 0;
  if (code > 8191) code = 8191;
  return (uint16_t)(code + 0.5f);
}

bool writeChannelCode(int ch) {                       // data pointer = 3, 5, 7, 9
  uint16_t code = codeFor(ch, regs[REG_VALUE + ch]);
  uint8_t b[2] = { (uint8_t)(code >> 8), (uint8_t)code };
  return writeRegisters(3 + 2 * ch, b, 2);
}

bool writeOnValue(int ch) {                           // ON value registers 26, 28, 30, 32
  uint16_t code = codeFor(ch, regs[REG_VALUE + ch]);
  uint8_t b[2] = { (uint8_t)(code >> 8), (uint8_t)code };
  return writeRegisters(26 + 2 * ch, b, 2);
}

bool writeEnableMask() { return writeRegister(25, (uint8_t)(regs[REG_ENABLE] & 0x0F)); }

// Mode config, codes, fail-safe settings, ON values, then the enable mask (ON values first)
bool sendNormalConfiguration() {
  if (!writeRegister(1, CURRENT_CHANNELS & 0x0F)) return false;   // bit n: 0 = voltage, 1 = current
  uint8_t normal[8];
  for (int ch = 0; ch < 4; ch++) {
    uint16_t code = codeFor(ch, regs[REG_VALUE + ch]);
    normal[ch * 2]     = (uint8_t)(code >> 8);
    normal[ch * 2 + 1] = (uint8_t)code;
  }
  if (!writeRegisters(3, normal, sizeof(normal))) return false;
  uint8_t safe[9] = { FAILSAFE_MODE, 0, 0, 0, 0, 0, 0, 0, 0 };
  if (!writeRegisters(11, safe, sizeof(safe))) return false;
  for (int ch = 0; ch < 4; ch++) if (!writeOnValue(ch)) return false;
  return writeEnableMask();
}

bool requestRecovery() {
  if (!sendNormalConfiguration()) return false;
  uint8_t check[24];
  if (!readSlave(check, sizeof(check))) return false;
  if (check[0] != (CURRENT_CHANNELS & 0x0F) || check[10] != FAILSAFE_MODE) {
    Serial.println("AQ4 recovery pre-check mismatch");
    return false;
  }
  return writeRegister(20, RECOVERY_CMD);
}

void serviceHeartbeat() {
  uint32_t now = millis();
  if (now - lastHeartbeat < HEARTBEAT_MS) return;
  lastHeartbeat = now;
  regs[REG_HEARTBEAT]++;

  uint8_t d[24];
  if (!readSlave(d, sizeof(d))) {
    if (++hbFail >= 3) {
      hbFail = 0;
      Wire.end();
      Wire.begin(SDA_PIN, SCL_PIN);
      Wire.setTimeOut(I2C_TIMEOUT_MS);
      Serial.println("AQ4: I2C driver restarted after repeated read failures");
    }
    regs[REG_STATUS] = 0;
    regs[REG_ACTIVE] = 0;
    Serial.printf("HB %u | X-AQ4 NOT RESPONDING\n", regs[REG_HEARTBEAT]);
    return;
  }
  hbFail = 0;
  if (!configured) {                  // start-up configuration did not get through: keep trying
    configured = sendNormalConfiguration();
    if (configured) Serial.println("AQ4: configuration sent");
  }
#if AQ4_DUMP
  Serial.print("AQ4 regs 1..24:");
  for (int i = 0; i < 24; i++) Serial.printf(" %02X", d[i]);
  Serial.println();
#endif

  uint8_t status = d[20];
  bool commFault = status & 0x01;
  bool hwFault   = status & 0x02;
  regs[REG_LATCH]  = (uint16_t)d[21] | ((uint16_t)d[22] << 8);
  regs[REG_ACTIVE] = d[23] & 0x0F;
  regs[REG_STATUS] = hwFault ? 3 : (commFault ? 2 : 1);

  if (commFault || hwFault) {
    uint32_t retryMs = commFault ? 0 : HW_RETRY_MS;
    if (now - lastRecovery >= retryMs) {
      lastRecovery = now;
      bool ok = requestRecovery();
      Serial.printf("AQ4 status=0x%02X latch=0x%04X recovery %s\n", status, regs[REG_LATCH], ok ? "sent" : "FAILED");
    }
  }

  Serial.printf("HB %u | status %u | enabled 0x%X | outputting 0x%X |", regs[REG_HEARTBEAT],
                regs[REG_STATUS], regs[REG_ENABLE], regs[REG_ACTIVE]);
  for (int ch = 0; ch < 4; ch++) Serial.printf(" CH%d %.2f", ch + 1, regs[REG_VALUE + ch] / 100.0f);
  if (ethStarted) Serial.printf(" | eth link %s", Ethernet.linkStatus() == LinkOFF ? "OFF (no cable)" : "ON");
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

bool valueOk(uint16_t addr, uint16_t v) {
  if (addr < 4)           return isCurrent(addr) ? (v >= 400 && v <= 2000) : (v <= 1000);
  if (addr == REG_ENABLE) return v <= 15;
  return false;
}

// Send what changed to the module. Value first, then ON values of newly switched ON channels, then the enable mask.
bool applyChanges(const uint16_t *old) {
  for (int ch = 0; ch < 4; ch++)
    if (regs[REG_VALUE + ch] != old[REG_VALUE + ch] && !writeChannelCode(ch)) return false;
  if (regs[REG_ENABLE] != old[REG_ENABLE]) {
    uint16_t added = regs[REG_ENABLE] & ~old[REG_ENABLE];
    for (int ch = 0; ch < 4; ch++)
      if (((added >> ch) & 1) && !writeOnValue(ch)) return false;
    if (!writeEnableMask()) return false;
  }
  return true;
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

  if (fc == 0x06) {
    if (len != 6)                    { sendException(c, req, 0x03); return; }
    uint16_t addr  = (req[8] << 8) | req[9];
    uint16_t value = (req[10] << 8) | req[11];
    if (addr >= REG_WRITABLE)        { sendException(c, req, 0x02); return; }
    if (!valueOk(addr, value))       { sendException(c, req, 0x03); return; }
    uint16_t old[REG_COUNT];
    memcpy(old, regs, sizeof(old));
    regs[addr] = value;
    if (!applyChanges(old)) {
      memcpy(regs, old, sizeof(old));
      sendException(c, req, 0x04);
      return;
    }
    c.write(req, 12);
    return;
  }

  if (fc == 0x10) {
    if (len < 8)                     { sendException(c, req, 0x03); return; }
    uint16_t addr = (req[8] << 8) | req[9];
    uint16_t qty  = (req[10] << 8) | req[11];
    uint8_t  bc   = req[12];
    if (qty < 1 || qty > 123 || bc != 2 * qty || len != 7 + bc) { sendException(c, req, 0x03); return; }
    if (addr + qty > REG_WRITABLE)   { sendException(c, req, 0x02); return; }
    for (uint16_t i = 0; i < qty; i++) {
      uint16_t v = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
      if (!valueOk(addr + i, v))     { sendException(c, req, 0x03); return; }
    }
    uint16_t old[REG_COUNT];
    memcpy(old, regs, sizeof(old));
    for (uint16_t i = 0; i < qty; i++) regs[addr + i] = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
    if (!applyChanges(old)) {
      memcpy(regs, old, sizeof(old));
      sendException(c, req, 0x04);
      return;
    }
    uint8_t r[12] = { req[0], req[1], 0, 0, 0, 6, req[6], 0x10, req[8], req[9], req[10], req[11] };
    c.write(r, 12);
    return;
  }

  sendException(c, req, 0x01);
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
    uint32_t t0 = millis();
    while (!ok && millis() - t0 < DHCP_WAIT_MS) {
      ok = (Ethernet.begin(mac, 1000, 1000) != 0);     // short tries, so the module heartbeat can run between them
      if (!ok) serviceHeartbeat();
    }
    if (!ok) Serial.println("DHCP failed, falling back to static IP");
  }
  if (!ok) Ethernet.begin(mac, staticIp, dnsIp, gatewayIp, subnetMask);

  if (Ethernet.hardwareStatus() == EthernetNoHardware) Serial.println("ERROR: Ethernet chip not found");
  if (Ethernet.linkStatus() == LinkOFF) Serial.println("WARNING: Ethernet cable not connected");
  ethStarted = true;
  Serial.print(ok ? "IP from DHCP: " : "Static IP: ");
  Serial.println(Ethernet.localIP());
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PORT_RST, OUTPUT);
  digitalWrite(PORT_RST, HIGH);       // release the expander reset, as in NORVI's AQ4 sketch
  pinMode(SD_CS, OUTPUT);             // SD card and display are unused: keep them off the shared SPI bus
  digitalWrite(SD_CS, HIGH);
  pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  delay(100);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  delay(300);

  for (int i = 0; i < REG_COUNT; i++) regs[i] = 0;
  for (int ch = 0; ch < 4; ch++) regs[REG_VALUE + ch] = isCurrent(ch) ? 400 : 0;   // all channels start OFF

  bool ok = false;
  for (int tries = 0; tries < 20 && !ok; tries++) {   // the module can start later than the X1
    ok = sendNormalConfiguration();
    if (!ok) delay(250);
  }
  configured = ok;
  regs[REG_STATUS] = ok ? 1 : 0;

  Serial.println("NORVI X1 + X-AQ4 Modbus TCP server");
  Serial.print("X-AQ4 at I2C 0x");
  Serial.print(AQ4_ADDR, HEX);
  Serial.println(ok ? ": configured" : ": NOT RESPONDING (check the module, the DIP address and AQ4_ADDR)");

  lastHeartbeat = millis() - HEARTBEAT_MS;
  serviceHeartbeat();                 // keep the module's heartbeat going before the Ethernet start-up
  startEthernet();
  server.begin();

  Serial.print("Modbus TCP server at ");
  Serial.print(Ethernet.localIP());
  Serial.print(":");
  Serial.print(MODBUS_PORT);
  Serial.print("  unit ID ");
  Serial.println(UNIT_ID);

  lastRequest = millis();
  lastHeartbeat = millis() - HEARTBEAT_MS;
}

void loop() {
  Ethernet.maintain();

  EthernetClient client = server.available();
  if (client) handleRequest(client);

  if (COMM_TIMEOUT_MS > 0 && regs[REG_ENABLE] != 0 && millis() - lastRequest > COMM_TIMEOUT_MS) {
    regs[REG_ENABLE] = 0;             // no Modbus traffic: switch every channel OFF (high impedance)
    writeEnableMask();
    Serial.println("Modbus timeout: all channels switched OFF");
  }

  serviceHeartbeat();
}