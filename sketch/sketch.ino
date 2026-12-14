/*
  NORVI X1 (CPU-ESPS3-X1) + X-UART-IO -> Modbus TCP server
  Port 502, unit ID 1, addresses are 0-based.
  Read:  function codes 03 and 04 (same block)
  Write: function code 06 (single register) and 16 (multiple registers), registers 2-3 only

  What the sketch does
  - Port A (terminals 1-2 RS485, or terminals 5-6 UART1): by default RS485. Everything it receives is
    published as "raw" data (text + bytes) so Node-RED can display it.
  - Port B (terminals 3-4 RS232, or terminals 7-8 UART2): by default RS232. Same raw receive.
  - Port A can be switched to UART1 and port B to UART2 from Node-RED (registers 2 and 3).
    RS485 and UART1 share IO5/IO6, RS232 and UART2 share IO7/IO10, so only one of each pair is live.

  Addr   Content                   Access      Notes
  0      Heartbeat                 read only   +1 every poll cycle (1 s)
  1      X-UART-IO mux status      read only   1 = PCA9539 (0x75) answers and P1_3 / P1_4 hold the expected values, 0 = not answering
  2      Port A mode               read/write  0 = RS485 (P1_3 = 0), 1 = UART1 (P1_3 = 1)
  3      Port B mode               read/write  0 = RS232 (P1_4 = 0), 1 = UART2 (P1_4 = 1)
  4      Port A raw: sequence      read only   +1 for every message received on port A
  5      Port A raw: length        read only   Bytes in the last message (0-64)
  6      Port A raw: total bytes   read only   Bytes received since start (wraps at 65535)
  7-38   Port A raw: data          read only   Last message, 2 bytes per register, first byte in the high byte
  39     Port B raw: sequence      read only   +1 for every message received on port B
  40     Port B raw: length        read only   Bytes in the last message (0-64)
  41     Port B raw: total bytes   read only   Bytes received since start (wraps at 65535)
  42-73  Port B raw: data          read only   Last message, 2 bytes per register, first byte in the high byte

  A "message" is a burst of bytes that ends with a line feed (0x0A), after RAW_GAP_MS of silence, or when 64
  bytes are collected. Node-RED reads once per second and sees the last message of that second.

  The X-UART-IO selects its interfaces with two lines of the X1's PCA9539 I2C expander (address 0x75, SDA = IO8,
  SCL = IO9): P1_3 (port A) and P1_4 (port B). Only these two bits are changed; the other bits of the
  expander (CS1-CS4 and so on) are left as they are. Pins: port A RX = IO5, TX = IO6; port B RX = IO7, TX = IO10.
  Receive only. The user guide shows no RS485 direction pin, so the sketch does not drive one.
  Not yet tested on hardware: see the test checklist in the README of this folder.
  Arduino IDE: PSRAM "QSPI PSRAM", USB CDC On Boot "Enabled", Flash Size 16MB (as in the X-UART-IO user guide).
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

#define RS485_BAUD       9600       // port A raw receive when port A = RS485
#define UART1_BAUD       9600       // port A raw receive when port A = UART1
#define RS232_BAUD       9600       // port B raw receive when port B = RS232
#define UART2_BAUD       9600       // port B raw receive when port B = UART2
#define RAW_FORMAT       SERIAL_8N1 // data bits / parity / stop bits of the raw ports, e.g. SERIAL_8E1
#define RAW_GAP_MS       30         // silence that ends a message
#define TEST_TX_MS       0          // 0 = off. Otherwise send "NORVI-TEST n" on port B, and on port A when it is UART1 (for loopback tests)
#define POLL_MS          1000       // heartbeat, mux check and Serial print period
// -----------------------

// X1 pins
#define SDA_PIN  8
#define SCL_PIN  9
#define PORTA_RX 5
#define PORTA_TX 6
#define PORTB_RX 7
#define PORTB_TX 10
#define ETH_SCK  12
#define ETH_MISO 13
#define ETH_MOSI 11
#define ETH_CS   1
#define ETH_RST  2

// PCA9539 (X1 expander) registers and the two mux bits (port 1)
#define EXP_ADDR     0x75
#define EXP_OUT1     0x03
#define EXP_CFG1     0x07
#define MUX_A_BIT    (1 << 3)       // P1_3: 0 = RS485, 1 = UART1
#define MUX_B_BIT    (1 << 4)       // P1_4: 0 = RS232, 1 = UART2
#define MUX_MASK     (MUX_A_BIT | MUX_B_BIT)

#define REG_HEARTBEAT   0
#define REG_MODULE      1
#define REG_MODE_A      2
#define REG_MODE_B      3
#define REG_A_SEQ       4           // A: seq, length, total, data (32 registers)
#define REG_B_SEQ       39          // B: seq, length, total, data (32 registers)
#define RAW_MAX         64
#define RAW_REGS        32
#define REG_COUNT       74

uint16_t regs[REG_COUNT];
EthernetServer server(MODBUS_PORT);
uint32_t lastPoll = 0;
uint32_t lastTestTx = 0;
uint16_t testCount = 0;

// Defined before the first function so the IDE's automatic prototypes can use it
struct RawPort {
  HardwareSerial *ser;
  uint16_t base;                 // first register: seq, length, total, data
  uint8_t  buf[RAW_MAX];
  uint8_t  n;
  uint32_t lastByte;
  uint16_t seq;
  uint16_t total;
  const char *name;
};

// ---- X1 expander over I2C (PCA9539) ----
bool expWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(EXP_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool expRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(EXP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)EXP_ADDR, (uint8_t)1) != 1) {
    while (Wire.available()) Wire.read();
    return false;
  }
  val = Wire.read();
  return true;
}

uint8_t wantedMuxBits() {
  return (regs[REG_MODE_A] ? MUX_A_BIT : 0) | (regs[REG_MODE_B] ? MUX_B_BIT : 0);
}

// Drive P1_3 / P1_4 from the mode registers. Only these two bits are changed.
// The output value is written first, then the pins are made outputs, so the level is right from the start.
bool applyMux() {
  uint8_t out, cfg;
  if (!expRead(EXP_OUT1, out) || !expRead(EXP_CFG1, cfg)) return false;
  out = (out & ~MUX_MASK) | wantedMuxBits();
  cfg = cfg & ~MUX_MASK;                      // 0 = output
  return expWrite(EXP_OUT1, out) && expWrite(EXP_CFG1, cfg);
}

// Once per poll cycle: is the expander there and still holding the wanted mux setup?
void checkMux() {
  uint8_t out = 0, cfg = 0xFF;
  bool ok = expRead(EXP_OUT1, out) && expRead(EXP_CFG1, cfg);
  if (ok && (((out & MUX_MASK) != wantedMuxBits()) || ((cfg & MUX_MASK) != 0))) {
    Serial.println("X-UART-IO mux setup lost, setting it up again");
    ok = applyMux();
  }
  regs[REG_MODULE] = ok ? 1 : 0;
}

// ---- Raw receive ports ----
RawPort portA = { &Serial1, REG_A_SEQ, {0}, 0, 0, 0, 0, "A" };
RawPort portB = { &Serial2, REG_B_SEQ, {0}, 0, 0, 0, 0, "B" };

void rawPublish(RawPort &p) {
  if (p.n == 0) return;
  p.seq++;
  regs[p.base]     = p.seq;
  regs[p.base + 1] = p.n;
  regs[p.base + 2] = p.total;
  for (int i = 0; i < RAW_REGS; i++) {
    uint8_t hi = (2 * i     < p.n) ? p.buf[2 * i]     : 0;
    uint8_t lo = (2 * i + 1 < p.n) ? p.buf[2 * i + 1] : 0;
    regs[p.base + 3 + i] = ((uint16_t)hi << 8) | lo;
  }
  Serial.print("Port ");
  Serial.print(p.name);
  Serial.print(" RX ");
  Serial.print(p.n);
  Serial.print(" bytes: ");
  for (int i = 0; i < p.n; i++) {
    uint8_t c = p.buf[i];
    if (c >= 32 && c < 127) Serial.write(c);
    else { Serial.print("<"); if (c < 16) Serial.print("0"); Serial.print(c, HEX); Serial.print(">"); }
  }
  Serial.println();
  p.n = 0;
}

void rawClear(RawPort &p) {
  while (p.ser->available()) p.ser->read();
  p.n = 0;
}

void rawService(RawPort &p) {
  while (p.ser->available()) {
    int c = p.ser->read();
    if (c < 0) break;
    p.lastByte = millis();
    p.total++;
    p.buf[p.n++] = (uint8_t)c;
    if (c == '\n' || p.n >= RAW_MAX) rawPublish(p);
  }
  if (p.n > 0 && millis() - p.lastByte > RAW_GAP_MS) rawPublish(p);
}

void startPortA() {
  portA.ser->end();
  portA.ser->begin(regs[REG_MODE_A] ? UART1_BAUD : RS485_BAUD, RAW_FORMAT, PORTA_RX, PORTA_TX);
  rawClear(portA);
}

void startPortB() {
  portB.ser->end();
  portB.ser->begin(regs[REG_MODE_B] ? UART2_BAUD : RS232_BAUD, RAW_FORMAT, PORTB_RX, PORTB_TX);
  rawClear(portB);
}

// ---- Modes ----
// Apply the mode registers: set the mux, then restart the serial port(s) whose mode changed.
bool applyModes(uint16_t oldA, uint16_t oldB) {
  if (!applyMux()) { regs[REG_MODULE] = 0; return false; }
  regs[REG_MODULE] = 1;
  delay(5);                                    // let the switches settle
  if (regs[REG_MODE_A] != oldA) startPortA();
  if (regs[REG_MODE_B] != oldB) startPortB();
  return true;
}

bool valueOk(uint16_t addr, uint16_t value) {
  return (addr == REG_MODE_A || addr == REG_MODE_B) && value <= 1;
}

// Optional loopback test: send a short text on the raw port(s) that can be looped back
void testTx() {
  if (TEST_TX_MS == 0 || millis() - lastTestTx < TEST_TX_MS) return;
  lastTestTx = millis();
  testCount++;
  char msg[32];
  snprintf(msg, sizeof(msg), "NORVI-TEST %u\r\n", testCount);
  portB.ser->print(msg);
  if (regs[REG_MODE_A]) portA.ser->print(msg);   // never on RS485: its direction control is not described
}

void printStatus() {
  Serial.print("HB ");
  Serial.print(regs[REG_HEARTBEAT]);
  Serial.print(" | A ");
  Serial.print(regs[REG_MODE_A] ? "UART1" : "RS485");
  Serial.print(" msgs ");
  Serial.print(portA.seq);
  Serial.print(" | B ");
  Serial.print(regs[REG_MODE_B] ? "UART2" : "RS232");
  Serial.print(" msgs ");
  Serial.print(portB.seq);
  Serial.print(" | mux ");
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
    if (addr != REG_MODE_A && addr != REG_MODE_B) { sendException(c, req, 0x02); return; }
    if (!valueOk(addr, value))       { sendException(c, req, 0x03); return; }
    uint16_t oldA = regs[REG_MODE_A], oldB = regs[REG_MODE_B];
    regs[addr] = value;
    if (!applyModes(oldA, oldB)) {   // the expander did not accept it: undo and report
      regs[REG_MODE_A] = oldA;
      regs[REG_MODE_B] = oldB;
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
    if (addr < REG_MODE_A || addr + qty > REG_MODE_B + 1)       { sendException(c, req, 0x02); return; }
    for (uint16_t i = 0; i < qty; i++) {                 // check everything first, then write
      uint16_t v = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
      if (!valueOk(addr + i, v))     { sendException(c, req, 0x03); return; }
    }
    uint16_t oldA = regs[REG_MODE_A], oldB = regs[REG_MODE_B];
    for (uint16_t i = 0; i < qty; i++) {
      regs[addr + i] = (req[13 + 2 * i] << 8) | req[14 + 2 * i];
    }
    if (!applyModes(oldA, oldB)) {
      regs[REG_MODE_A] = oldA;
      regs[REG_MODE_B] = oldB;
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
  for (int i = 0; i < REG_COUNT; i++) regs[i] = 0;   // port A = RS485, port B = RS232

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(50);               // a missing module must not block the loop
  regs[REG_MODULE] = applyMux() ? 1 : 0;

  Serial.begin(115200);
  delay(2000);
  Serial.println("NORVI X1 + X-UART-IO Modbus TCP server (raw receive, no XY-MD02)");
  Serial.print("X-UART-IO mux (PCA9539 at I2C 0x");
  Serial.print(EXP_ADDR, HEX);
  Serial.println(regs[REG_MODULE] ? "): found" : "): NOT FOUND (check the module and its seating on the expansion bus)");

  startPortA();
  startPortB();

  startEthernet();
  server.begin();

  Serial.print("Modbus TCP server at ");
  Serial.print(Ethernet.localIP());
  Serial.print(":");
  Serial.print(MODBUS_PORT);
  Serial.print("  unit ID ");
  Serial.println(UNIT_ID);
}

void loop() {
  Ethernet.maintain();

  EthernetClient client = server.available();
  if (client) handleRequest(client);

  rawService(portA);                                // port A: RS485 or UART1
  rawService(portB);                                // port B: RS232 or UART2
  testTx();

  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();
    regs[REG_HEARTBEAT]++;
    checkMux();
    printStatus();
  }
}