/*
  SX1262 868 MHz spectrum scanner, Bluetooth Low Energy version
  Board: Seeed XIAO ESP32S3 + Wio SX1262 kit (B2B connector)

  The board advertises as "LoRaScanner868" and offers two Bluetooth services:

  1. Bluetooth serial (Nordic UART Service, the common BLE serial profile)
       6e400001-b5a3-f393-e0a9-e50e24dcca9e
       ...0002 RX  write   commands, one per line (same as USB serial)
       ...0003 TX  notify  the same text lines as USB serial
     Used by scanner_view.py ("python scanner_view.py ble") and by any
     BLE serial terminal app (for example "Serial Bluetooth Terminal" on Android).
     Over Bluetooth, zero span lines carry the strongest sample of every 0.5 ms
     (interval field 500) to fit the radio link; USB still sends every 0.1 ms.

  2. Compact binary service for the web app
       a3c87500-8ed3-4bdf-8a39-a01bebede295
       ...501 DATA  notify  binary sweep and zero span packets
       ...502 CMD   write   text command
       ...503 INFO  read    JSON with the current settings
     DATA packets (little endian):
       sweep chunk: 0x01, seq, chunkIndex, chunkCount, payload part
         whole payload = u32 startHz, u32 stepHz, u32 bwHz, u16 n, n peak bytes, n average bytes
       zero span:   0x02, gen, u16 intervalUs, u32 freqHz, u32 bwHz, samples
       Every level byte is raw RSSI: dBm = byte / -2

  Data is only sent on a service the connected client has written to at least once
  (the web app and scanner_view.py send INFO when they connect; in a terminal app, type INFO).
  One Bluetooth client at a time. USB serial keeps working alongside.

  Serial commands (USB or Bluetooth serial):
    SWEEP <startHz> <stopHz> <stepHz>   BW <hz>   DWELL <us>   ZERO <hz>   RUN   INFO

  Arduino IDE: board "XIAO_ESP32S3", USB CDC On Boot: Enabled.
  Uses the BLE library that comes with the ESP32 core, nothing to install.
*/

#include <Arduino.h>
#include <SPI.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>              // only the older Bluedroid stack needs this added by hand
#endif
#include <esp_system.h>
#include <algorithm>

#define BLE_NAME "LoRaScanner868"
#define SVC_UUID  "a3c87500-8ed3-4bdf-8a39-a01bebede295"
#define DATA_UUID "a3c87501-8ed3-4bdf-8a39-a01bebede295"
#define CMD_UUID  "a3c87502-8ed3-4bdf-8a39-a01bebede295"
#define INFO_UUID "a3c87503-8ed3-4bdf-8a39-a01bebede295"
#define NUS_UUID    "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// Pin mapping for the XIAO ESP32S3 + Wio SX1262 kit
static const int PIN_SCK  = 7;
static const int PIN_MISO = 8;
static const int PIN_MOSI = 9;
static const int PIN_NSS  = 41;
static const int PIN_RST  = 42;
static const int PIN_BUSY = 40;
static const int PIN_DIO1 = 39;
static const int PIN_RXEN = 38;   // RF switch RX enable (same as Meshtastic variant)

static SPISettings spiCfg(8000000, MSBFIRST, SPI_MODE0);

// SX126x opcodes
enum : uint8_t {
  OP_SET_STANDBY        = 0x80,
  OP_SET_RX             = 0x82,
  OP_SET_RF_FREQ        = 0x86,
  OP_SET_PACKET_TYPE    = 0x8A,
  OP_SET_MOD_PARAMS     = 0x8B,
  OP_SET_PACKET_PARAMS  = 0x8C,
  OP_CALIBRATE          = 0x89,
  OP_CALIBRATE_IMAGE    = 0x98,
  OP_SET_REGULATOR      = 0x96,
  OP_SET_DIO3_TCXO      = 0x97,
  OP_SET_DIO2_RFSWITCH  = 0x9D,
  OP_GET_RSSI_INST      = 0x15,
  OP_GET_DEVICE_ERRORS  = 0x17,
  OP_CLR_DEVICE_ERRORS  = 0x07,
  OP_WRITE_REG          = 0x0D,
  OP_READ_REG           = 0x1D,
};

// GFSK RX bandwidth table (double sided, Hz) and register code
struct BwEntry { uint32_t hz; uint8_t code; };
static const BwEntry BW_TABLE[] = {
  {4800, 0x1F}, {5800, 0x17}, {7300, 0x0F}, {9700, 0x1E}, {11700, 0x16},
  {14600, 0x0E}, {19500, 0x1D}, {23400, 0x15}, {29300, 0x0D}, {39000, 0x1C},
  {46900, 0x14}, {58600, 0x0C}, {78200, 0x1B}, {93800, 0x13}, {117300, 0x0B},
  {156200, 0x1A}, {187200, 0x12}, {234300, 0x0A}, {312000, 0x19},
  {373600, 0x11}, {467000, 0x09},
};

// Scan settings (defaults cover the whole EU 863 to 870 MHz SRD band)
static volatile uint32_t sweepStart = 863000000;
static volatile uint32_t sweepStop  = 870000000;
static volatile uint32_t sweepStep  = 25000;
static volatile uint32_t bwHz       = 29300;
static volatile uint32_t dwellUs    = 1000;
static volatile uint32_t settleUs   = 400;
static volatile bool     zeroMode   = false;
static volatile uint32_t zeroFreq   = 868100000;
static const uint32_t ZERO_INTERVAL_US = 100;
static const int ZERO_BLOCK = 500;

static const int MAX_POINTS = 2000;
static float peakBuf[MAX_POINTS];
static float avgBuf[MAX_POINTS];

// Low level SPI

static bool waitBusy(uint32_t timeoutUs = 100000) {
  uint32_t t0 = micros();
  while (digitalRead(PIN_BUSY)) {
    if (micros() - t0 > timeoutUs) return false;
  }
  return true;
}

static void sxCmd(uint8_t op, const uint8_t *data = nullptr, size_t n = 0) {
  waitBusy();
  SPI.beginTransaction(spiCfg);
  digitalWrite(PIN_NSS, LOW);
  SPI.transfer(op);
  for (size_t i = 0; i < n; i++) SPI.transfer(data[i]);
  digitalWrite(PIN_NSS, HIGH);
  SPI.endTransaction();
}

static void sxRead(uint8_t op, uint8_t *out, size_t n) {
  waitBusy();
  SPI.beginTransaction(spiCfg);
  digitalWrite(PIN_NSS, LOW);
  SPI.transfer(op);
  SPI.transfer(0x00);
  for (size_t i = 0; i < n; i++) out[i] = SPI.transfer(0x00);
  digitalWrite(PIN_NSS, HIGH);
  SPI.endTransaction();
}

static void writeReg(uint16_t addr, uint8_t val) {
  uint8_t d[3] = { (uint8_t)(addr >> 8), (uint8_t)addr, val };
  sxCmd(OP_WRITE_REG, d, 3);
}

static uint8_t readReg(uint16_t addr) {
  waitBusy();
  SPI.beginTransaction(spiCfg);
  digitalWrite(PIN_NSS, LOW);
  SPI.transfer(OP_READ_REG);
  SPI.transfer(addr >> 8);
  SPI.transfer(addr & 0xFF);
  SPI.transfer(0x00);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_NSS, HIGH);
  SPI.endTransaction();
  return v;
}

static uint16_t getErrors() {
  uint8_t e[2];
  sxRead(OP_GET_DEVICE_ERRORS, e, 2);
  return ((uint16_t)e[0] << 8) | e[1];
}

// Radio control

static void setStandbyXosc() {
  uint8_t m = 0x01;
  sxCmd(OP_SET_STANDBY, &m, 1);
}

static void setFreq(uint32_t hz) {
  uint32_t r = (uint32_t)(((uint64_t)hz << 25) / 32000000ULL);
  uint8_t d[4] = { (uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r };
  sxCmd(OP_SET_RF_FREQ, d, 4);
}

static void setRxContinuous() {
  uint8_t d[3] = { 0xFF, 0xFF, 0xFF };
  sxCmd(OP_SET_RX, d, 3);
}

static uint32_t applyBandwidth(uint32_t wantHz) {
  const BwEntry *best = &BW_TABLE[0];
  for (const BwEntry &e : BW_TABLE) {
    if (labs((long)e.hz - (long)wantHz) < labs((long)best->hz - (long)wantHz)) best = &e;
  }
  uint32_t br = std::max<uint32_t>(600, best->hz / 2);
  uint32_t brReg = 1024000000UL / br;
  uint32_t fdev = best->hz / 4;
  uint32_t fdevReg = (uint32_t)(((uint64_t)fdev << 25) / 32000000ULL);
  uint8_t d[8] = {
    (uint8_t)(brReg >> 16), (uint8_t)(brReg >> 8), (uint8_t)brReg,
    0x00,
    best->code,
    (uint8_t)(fdevReg >> 16), (uint8_t)(fdevReg >> 8), (uint8_t)fdevReg
  };
  setStandbyXosc();
  sxCmd(OP_SET_MOD_PARAMS, d, 8);
  settleUs = std::max<uint32_t>(300, 20000000UL / best->hz);
  return best->hz;
}

static bool radioInit() {
  pinMode(PIN_NSS, OUTPUT);
  digitalWrite(PIN_NSS, HIGH);
  pinMode(PIN_RST, OUTPUT);
  pinMode(PIN_BUSY, INPUT);
  pinMode(PIN_DIO1, INPUT);
  pinMode(PIN_RXEN, OUTPUT);
  digitalWrite(PIN_RXEN, HIGH);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NSS);

  digitalWrite(PIN_RST, LOW);
  delay(2);
  digitalWrite(PIN_RST, HIGH);
  delay(10);
  if (!waitBusy(200000)) {
    Serial.println("#ERR BUSY stuck high after reset");
    return false;
  }

  uint8_t m = 0x00;
  sxCmd(OP_SET_STANDBY, &m, 1);

  uint8_t sw = readReg(0x0740);
  Serial.printf("#INFO reg 0x0740 = 0x%02X (expect 0x14)\n", sw);
  if (sw != 0x14) {
    Serial.println("#ERR SX1262 not responding, check the B2B connector is seated");
    return false;
  }

  uint8_t tcxo[4] = { 0x02, 0x00, 0x01, 0x40 };   // 1.8 V, 5 ms
  sxCmd(OP_SET_DIO3_TCXO, tcxo, 4);
  uint8_t cal = 0x7F;
  sxCmd(OP_CALIBRATE, &cal, 1);
  delay(5);
  waitBusy();
  uint8_t clr[2] = { 0, 0 };
  sxCmd(OP_CLR_DEVICE_ERRORS, clr, 2);

  uint8_t reg = 0x01;
  sxCmd(OP_SET_REGULATOR, &reg, 1);
  uint8_t sw2 = 0x01;
  sxCmd(OP_SET_DIO2_RFSWITCH, &sw2, 1);
  uint8_t pt = 0x00;
  sxCmd(OP_SET_PACKET_TYPE, &pt, 1);

  setStandbyXosc();
  uint8_t img[2] = { 0xD7, 0xDB };        // image calibration 863 to 870 MHz
  sxCmd(OP_CALIBRATE_IMAGE, img, 2);
  delay(5);

  bwHz = applyBandwidth(bwHz);

  uint8_t pp[9] = { 0x00, 0x10, 0x04, 0x10, 0x00, 0x01, 0xFF, 0x01, 0x00 };
  sxCmd(OP_SET_PACKET_PARAMS, pp, 9);

  writeReg(0x08AC, 0x96);                 // RX boosted gain

  uint16_t err = getErrors();
  Serial.printf("#INFO device errors = 0x%04X\n", err);
  if (err & 0x0020) Serial.println("#WARN XOSC start error, TCXO setting may be wrong");
  if (err & 0x0040) Serial.println("#WARN PLL lock error");

  setFreq(sweepStart);
  setRxContinuous();
  return true;
}

static inline uint8_t rssiRaw() {
  uint8_t v;
  sxRead(OP_GET_RSSI_INST, &v, 1);
  return v;                               // dBm = v / -2
}

static void tuneAndListen(uint32_t hz) {
  setStandbyXosc();
  setFreq(hz);
  setRxContinuous();
  delayMicroseconds(settleUs);
}

static void measure(float &peak, float &avg) {
  float pk = -200.0f;
  double lin = 0;
  uint32_t n = 0;
  uint32_t t0 = micros();
  do {
    float r = -(float)rssiRaw() / 2.0f;
    if (r > pk) pk = r;
    lin += pow(10.0, r / 10.0);
    n++;
  } while (micros() - t0 < dwellUs);
  peak = pk;
  avg = 10.0f * log10f((float)(lin / n));
}

static inline uint8_t toRaw(float dbm) {
  int v = (int)lroundf(-2.0f * dbm);
  return (uint8_t)constrain(v, 0, 255);
}

// Bluetooth state
static SemaphoreHandle_t dataLock;
static const int CMD_QUEUE = 8;
static String cmdQueue[CMD_QUEUE];
static bool cmdFromNus[CMD_QUEUE];
static int cmdHead = 0, cmdCount = 0;

static BLEServer *bleServer = nullptr;
static BLECharacteristic *dataChar = nullptr;
static BLECharacteristic *infoChar = nullptr;
static BLECharacteristic *nusTx = nullptr;
// A client gets data on a service once it has written to it (the web app sends
// INFO on connect, the Python viewer too, a terminal app after its first command).
// This works the same on both Bluetooth stacks and keeps the link free otherwise.
static volatile bool wantData = false;
static volatile bool wantNus = false;
static volatile uint32_t connectEvents = 0, disconnectEvents = 0;   // counted in callbacks, printed by loop
static const int PIN_LED = 21;          // XIAO ESP32S3 user LED (on when LOW)
static uint32_t sweepCount = 0;
static volatile bool bleConnected = false;
static volatile uint16_t bleMtu = 23;   // reported by the stack through a callback; 23 is the Bluetooth minimum
static uint8_t sweepSeq = 0;
static uint8_t zGen = 0;
static const int ZERO_DECIM = 5;         // send the strongest of every 5 samples (500 us bins)

static bool serialStream = false;

static String infoJson() {
  uint32_t n = (sweepStop - sweepStart) / sweepStep + 1;
  char b[240];
  snprintf(b, sizeof(b),
           "{\"mode\":\"%s\",\"start\":%lu,\"stop\":%lu,\"step\":%lu,\"points\":%lu,"
           "\"bw\":%lu,\"dwell\":%lu,\"zero\":%lu}",
           zeroMode ? "zero" : "sweep",
           (unsigned long)sweepStart, (unsigned long)sweepStop, (unsigned long)sweepStep,
           (unsigned long)n, (unsigned long)bwHz, (unsigned long)dwellUs,
           (unsigned long)zeroFreq);
  return String(b);
}

static void updateInfoChar() {
  if (!infoChar) return;
  String j = infoJson();
  infoChar->setValue((uint8_t *)j.c_str(), j.length());
}

// Commands (run only on the radio loop)
static String handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return "";
  char buf[96];
  line.toCharArray(buf, sizeof(buf));
  char *tok = strtok(buf, " ");
  if (!tok) return "";
  String c(tok);
  auto nextU = []() -> uint32_t { char *t = strtok(nullptr, " "); return t ? strtoul(t, nullptr, 10) : 0; };

  if (c == "SWEEP") {
    uint32_t a = nextU(), b = nextU(), s = nextU();
    if (a >= 150000000 && b > a && b <= 960000000 && s >= 1000 && (b - a) / s + 1 <= MAX_POINTS) {
      sweepStart = a; sweepStop = b; sweepStep = s;
      zeroMode = false;
    } else {
      return "#ERR SWEEP needs start stop step in Hz, max 2000 points";
    }
  } else if (c == "BW") {
    bwHz = applyBandwidth(nextU());
    setRxContinuous();
  } else if (c == "DWELL") {
    uint32_t d = nextU();
    if (d >= 50 && d <= 1000000) dwellUs = d;
  } else if (c == "ZERO") {
    uint32_t f = nextU();
    if (f >= 150000000 && f <= 960000000) {
      zeroFreq = f; zeroMode = true; zGen++;
      tuneAndListen(zeroFreq);
    }
  } else if (c == "RUN") {
    zeroMode = false;
  } else if (c != "INFO") {
    return "#ERR unknown command";
  }
  updateInfoChar();
  return "#INFO " + infoJson();
}

static void pollSerial() {
  static String acc;
  while (Serial.available()) {
    serialStream = true;
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      String r = handleCommand(acc);
      if (r.length()) Serial.println(r);
      acc = "";
    } else if (acc.length() < 90) {
      acc += ch;
    }
  }
}

static void nusSendLine(const String &s);

static void pollBleCommands() {
  for (;;) {
    String c;
    bool fromNus = false;
    xSemaphoreTake(dataLock, portMAX_DELAY);
    if (cmdCount > 0) {
      c = cmdQueue[cmdHead];
      fromNus = cmdFromNus[cmdHead];
      cmdHead = (cmdHead + 1) % CMD_QUEUE;
      cmdCount--;
    }
    xSemaphoreGive(dataLock);
    if (c.length() == 0) return;
    String r = handleCommand(c);
    if (fromNus && r.length()) nusSendLine(r);
  }
}

static void pollInputs() {
  pollSerial();
  pollBleCommands();
}

// Bluetooth callbacks (run on core 0)

class ServerCb : public BLEServerCallbacks {
  // Plain overload exists on both Bluetooth stacks (Bluedroid and NimBLE)
  // Keep these short: they run inside the Bluetooth stack's task, so no printing here
  void onConnect(BLEServer *s) override {
    wantData = wantNus = false;
    bleConnected = true;
    connectEvents++;
  }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    wantData = wantNus = false;
    disconnectEvents++;
    bleMtu = 23;
    BLEDevice::startAdvertising();
  }
  // Packet size agreed with the client. Taken from the event itself, because
  // asking the library for it from the main loop froze the board on NimBLE.
#if defined(CONFIG_NIMBLE_ENABLED)
  void onMtuChanged(BLEServer *s, ble_gap_conn_desc *desc, uint16_t mtu) override {
    bleMtu = mtu;
  }
#elif defined(CONFIG_BLUEDROID_ENABLED)
  void onMtuChanged(BLEServer *s, esp_ble_gatts_cb_param_t *param) override {
    bleMtu = param->mtu.mtu;
  }
#endif
};

static void queueCommand(const String &s, bool fromNus) {
  if (s.length() == 0 || s.length() > 90) return;
  xSemaphoreTake(dataLock, portMAX_DELAY);
  if (cmdCount < CMD_QUEUE) {
    int slot = (cmdHead + cmdCount) % CMD_QUEUE;
    cmdQueue[slot] = s;
    cmdFromNus[slot] = fromNus;
    cmdCount++;
  }
  xSemaphoreGive(dataLock);
}

// Web app command characteristic: one command per write
class CmdCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    wantData = true;
    queueCommand(String(c->getValue().c_str()), false);   // getValue is String or std::string depending on core
  }
};

// Bluetooth serial RX: text may arrive in pieces, commands end with a newline
class NusRxCb : public BLECharacteristicCallbacks {
  String acc;
  void onWrite(BLECharacteristic *c) override {
    wantNus = true;
    String in = String(c->getValue().c_str());
    for (unsigned i = 0; i < in.length(); i++) {
      char ch = in[i];
      if (ch == '\n' || ch == '\r') { queueCommand(acc, true); acc = ""; }
      else if (acc.length() < 90) acc += ch;
    }
  }
};

static void startBle() {
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(517);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCb());
  BLEService *svc = bleServer->createService(SVC_UUID);

  dataChar = svc->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
#if defined(CONFIG_BLUEDROID_ENABLED)
  dataChar->addDescriptor(new BLE2902());
#endif

  BLECharacteristic *cmdChar = svc->createCharacteristic(
      CMD_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmdChar->setCallbacks(new CmdCb());

  infoChar = svc->createCharacteristic(INFO_UUID, BLECharacteristic::PROPERTY_READ);
  updateInfoChar();

  svc->start();

  BLEService *nus = bleServer->createService(NUS_UUID);
  nusTx = nus->createCharacteristic(NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
#if defined(CONFIG_BLUEDROID_ENABLED)
  nusTx->addDescriptor(new BLE2902());
#endif
  BLECharacteristic *nusRx = nus->createCharacteristic(
      NUS_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  nusRx->setCallbacks(new NusRxCb());
  nus->start();

  // Only one 128 bit UUID fits in the advertisement; clients find the
  // device by name and discover both services after connecting.
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("#INFO Bluetooth advertising as \"%s\"\n", BLE_NAME);
}

// Usable bytes per notification for the current connection
static size_t blePayload() {
  uint16_t mtu = bleMtu;
  if (mtu < 23) mtu = 23;
  return std::min<size_t>(mtu - 3, 512);
}

static bool dataOn() { return bleConnected && wantData; }
static bool nusOn()  { return bleConnected && wantNus; }

// Send one text line over Bluetooth serial, split to the link's packet size
static void nusSendLine(const String &s) {
  if (!nusOn()) return;
  String t = s + "\n";
  size_t part = blePayload(), len = t.length();
  for (size_t off = 0; off < len; off += part) {
    size_t n = std::min(part, len - off);
    nusTx->setValue((uint8_t *)t.c_str() + off, n);
    nusTx->notify();
    if (off + n < len) delay(3);
    if (!bleConnected) return;
  }
}

static void bleSend(const uint8_t *p, size_t len) {
  dataChar->setValue((uint8_t *)p, len);
  dataChar->notify();
}

static void sendSweepBle(uint32_t start, uint32_t step, uint32_t n) {
  static uint8_t payload[14 + 2 * MAX_POINTS];
  static uint8_t pkt[516];
  memcpy(payload, &start, 4);
  memcpy(payload + 4, &step, 4);
  uint32_t bw = bwHz;
  memcpy(payload + 8, &bw, 4);
  uint16_t n16 = n;
  memcpy(payload + 12, &n16, 2);
  for (uint32_t i = 0; i < n; i++) {
    payload[14 + i] = toRaw(peakBuf[i]);
    payload[14 + n + i] = toRaw(avgBuf[i]);
  }
  size_t total = 14 + 2 * n;
  size_t part = blePayload() - 4;
  uint8_t count = (total + part - 1) / part;
  sweepSeq++;
  for (uint8_t k = 0; k < count; k++) {
    size_t off = k * part, len = std::min(part, total - off);
    pkt[0] = 0x01; pkt[1] = sweepSeq; pkt[2] = k; pkt[3] = count;
    memcpy(pkt + 4, payload + off, len);
    bleSend(pkt, len + 4);
    delay(4);                              // pacing so the stack does not drop packets
    if (!bleConnected) return;
  }
}

static void sendZeroBle(const uint8_t *raw, int count) {
  static uint8_t pkt[516];
  uint16_t iv = ZERO_INTERVAL_US * ZERO_DECIM;
  uint32_t f = zeroFreq, bw = bwHz;
  size_t maxSamples = blePayload() - 12;
  int bins = count / ZERO_DECIM;
  int sent = 0;
  while (sent < bins) {
    int m = std::min<int>(bins - sent, maxSamples);
    pkt[0] = 0x02; pkt[1] = zGen;
    memcpy(pkt + 2, &iv, 2);
    memcpy(pkt + 4, &f, 4);
    memcpy(pkt + 8, &bw, 4);
    for (int j = 0; j < m; j++) {
      uint8_t best = 255;                    // smallest raw byte = strongest signal
      for (int k = 0; k < ZERO_DECIM; k++) best = std::min(best, raw[(sent + j) * ZERO_DECIM + k]);
      pkt[12 + j] = best;
    }
    bleSend(pkt, 12 + m);
    sent += m;
  }
}

// Text lines (same format on USB and Bluetooth serial)
static void addNum(String &s, float v) {
  char t[12];
  snprintf(t, sizeof(t), ",%.1f", v);
  s += t;
}

static String sweepLine(uint32_t start, uint32_t step, uint32_t n) {
  String s;
  s.reserve(48 + n * 14);
  char h[64];
  snprintf(h, sizeof(h), "SWP,%lu,%lu,%lu,%lu", (unsigned long)start, (unsigned long)step,
           (unsigned long)bwHz, (unsigned long)n);
  s += h;
  for (uint32_t i = 0; i < n; i++) addNum(s, peakBuf[i]);
  for (uint32_t i = 0; i < n; i++) addNum(s, avgBuf[i]);
  return s;
}

// decim > 1: keep the strongest sample of each group (smallest raw byte)
static String zeroLine(const uint8_t *raw, int count, int decim) {
  int m = count / decim;
  String s;
  s.reserve(48 + m * 7);
  char h[64];
  snprintf(h, sizeof(h), "ZS,%lu,%lu,%lu,%d", (unsigned long)zeroFreq, (unsigned long)bwHz,
           (unsigned long)(ZERO_INTERVAL_US * decim), m);
  s += h;
  for (int j = 0; j < m; j++) {
    uint8_t best = 255;
    for (int k = 0; k < decim; k++) best = std::min(best, raw[j * decim + k]);
    addNum(s, -best / 2.0f);
  }
  return s;
}

void setup() {
  Serial.begin(921600);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  Serial.println("#INFO SX1262 868 scanner (Bluetooth) starting");
  Serial.printf("#INFO reset reason %d (1 power on, 3 software, 4 crash, 5/6/7 watchdog, 9 brownout)\n",
                (int)esp_reset_reason());
#if defined(CONFIG_NIMBLE_ENABLED)
  Serial.println("#INFO Bluetooth stack: NimBLE");
#else
  Serial.println("#INFO Bluetooth stack: Bluedroid");
#endif

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  dataLock = xSemaphoreCreateMutex();
  if (!radioInit()) {
    while (true) { Serial.println("#ERR radio init failed"); delay(2000); }
  }
  startBle();
  Serial.println("#INFO " + infoJson());
}

// Status from the main loop: Bluetooth events and a heartbeat every 5 s
static void reportStatus() {
  static uint32_t seenConn = 0, seenDisc = 0, lastBeat = 0;
  if (connectEvents != seenConn) {
    seenConn = connectEvents;
    Serial.println("#INFO Bluetooth client connected");
  }
  if (disconnectEvents != seenDisc) {
    seenDisc = disconnectEvents;
    Serial.println("#INFO Bluetooth client disconnected, advertising again");
  }
  if (millis() - lastBeat > 5000) {
    lastBeat = millis();
    Serial.printf("#BEAT up %lus sweeps %lu bt %s mtu %u data %d serial %d heap %u\n",
                  (unsigned long)(millis() / 1000), (unsigned long)sweepCount,
                  bleConnected ? "connected" : "advertising", (unsigned)bleMtu, (int)wantData, (int)wantNus,
                  (unsigned)ESP.getFreeHeap());
  }
}

void loop() {
  pollInputs();
  reportStatus();

  if (zeroMode) {
    static uint8_t blk[ZERO_BLOCK];
    uint32_t next = micros();
    for (int i = 0; i < ZERO_BLOCK; i++) {
      while ((int32_t)(micros() - next) < 0) {}
      blk[i] = rssiRaw();
      next += ZERO_INTERVAL_US;
    }
    if (dataOn()) sendZeroBle(blk, ZERO_BLOCK);
    if (serialStream) Serial.println(zeroLine(blk, ZERO_BLOCK, 1));
    if (nusOn()) nusSendLine(zeroLine(blk, ZERO_BLOCK, ZERO_DECIM));
    yield();
    return;
  }

  uint32_t start = sweepStart, step = sweepStep;
  uint32_t n = (sweepStop - start) / step + 1;
  for (uint32_t i = 0; i < n; i++) {
    tuneAndListen(start + i * step);
    measure(peakBuf[i], avgBuf[i]);
    if ((i & 31) == 0) {
      pollInputs();
      if (zeroMode || sweepStart != start || sweepStep != step) return;   // settings changed
    }
  }

  sweepCount++;
  digitalWrite(PIN_LED, (sweepCount & 1) ? LOW : HIGH);    // LED blinks while the scan loop runs
  if (dataOn()) sendSweepBle(start, step, n);
  if (serialStream || nusOn()) {
    String line = sweepLine(start, step, n);
    if (serialStream) Serial.println(line);
    nusSendLine(line);
  }
  delay(1);
}
