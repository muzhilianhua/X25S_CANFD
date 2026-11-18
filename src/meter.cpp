#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FD.h>
#include "config.h"
#include "bench_settings.h"
#include "clock_probe.h"
#include "rx_activity.h"
#include <cstring>

// BENCH ONLY. Physically disconnect motor CANH/CANL before issuing "meter isolated".
// ExternalLoopBack drives the transceiver, but MCP2518FD receives its own bits
// internally: echo=... does NOT test ATA6563 RXD or the cable receive path.
ACAN2517FD can(config::CS, SPI, config::INT);
bool ready = false, running = false, pending = false;
bool driverStarted = false;
bool measuring = false;
uint32_t initError = 0, started = 0, pendingAt = 0, sent = 0, echoed = 0;
void serviceMeter();
void pollSerial();
void pumpActivity() { serviceMeter(); pollSerial(); }

// Read-only register snapshot at a conservative SPI clock. SPI transactions
// serialize access with the driver's ESP32 interrupt task; driver source stays unchanged.
uint32_t readRegister(uint16_t address) {
  SPI.beginTransaction(SPISettings(800000, MSBFIRST, SPI_MODE0));
  digitalWrite(config::CS, LOW);
  SPI.transfer(uint8_t(0x30 | ((address >> 8) & 0x0F)));
  SPI.transfer(uint8_t(address));
  uint32_t value = 0;
  for (unsigned i=0;i<4;++i) value |= uint32_t(SPI.transfer(0)) << (8*i);
  digitalWrite(config::CS, HIGH); SPI.endTransaction();
  return value;
}
void registers(const char *where) {
  const uint32_t con=readRegister(0x000), osc=readRegister(0xE00);
  Serial.printf("METER_RAW where=%s CON=0x%08lX REQOP=%u OPMOD=%u OSC=0x%08lX TREC=0x%08lX BDIAG1=0x%08lX\n",
    where, static_cast<unsigned long>(con), unsigned((con>>24)&7), unsigned((con>>21)&7),
    static_cast<unsigned long>(osc), static_cast<unsigned long>(readRegister(0x034)),
    static_cast<unsigned long>(readRegister(0x03C)));
}

void status() {
  Serial.printf("METER fw=3 active=%u ready=%u init=0x%08lX mode=%u bitrate=%lu sent=%lu echo=%lu elapsed_ms=%lu\n",
    running, ready, static_cast<unsigned long>(initError), unsigned((readRegister(0x000)>>21)&7),
    static_cast<unsigned long>(bench::METER_BITRATE), static_cast<unsigned long>(sent),
    static_cast<unsigned long>(echoed), static_cast<unsigned long>(running ? millis() - started : 0));
}
bool initializeMode(bool external) {
  ready = false; pending = false;
  bool endConfirmed = true;
  if (driverStarted) {
    // end() aborts/requests Configuration, resets chip, detaches INT, deletes its
    // task and buffers even if its short Configuration acknowledgement times out.
    endConfirmed = can.end(); driverStarted = false;
  }
  auto settings = bench::meterSettings(config::OSCILLATOR_MHZ, external);
  ACAN2517FDFilters filters; filters.appendPassAllFilter(nullptr);
  initError = can.begin(settings, [] { can.isr(); }, filters);
  driverStarted = true; // begin can allocate a task even when its mode wait times out.
  const uint32_t con = readRegister(0x000);
  const unsigned actual = (con>>21)&7;
  ready = initError == 0 && actual == unsigned(settings.mRequestedMode);
  Serial.printf("METER_INIT fw=3 target=%u actual=%u code=0x%08lX prior_config_ack=%u\n",
    unsigned(settings.mRequestedMode), actual, static_cast<unsigned long>(initError), endConfirmed);
  registers(ready ? "mode_ready" : "mode_failed_before_reset");
  if (!ready) {
    can.end(); driverStarted = false; // Leave reset/configuration, no queued tests.
    Serial.println("METER init failed; controller reset, no test frame queued. Save METER_INIT/METER_RAW; stop can retry idle initialization.");
  }
  return ready;
}
void stopTest(const char *why) {
  running = false; pending = false;
  initializeMode(false);
  Serial.printf("METER stopped: %s. Measure idle H-GND and L-GND.\n", why); status();
}
void command(char *s) {
  if (measuring && strcmp(s,"stop")) {
    Serial.println("ERR RX activity test in progress; use stop or !, or wait for 10 s deadline"); return;
  }
  if (!strcmp(s, "status") || !strcmp(s, "diag")) { status(); registers("user_diag"); return; }
  if (!strcmp(s, "clock")) {
    if (running) Serial.println("ERR stop meter output before measuring CLKO");
    else if (ready) measureControllerClock();
    else Serial.println("ERR CAN controller not initialized");
    return;
  }
  if (!strcmp(s, "stop")) { stopTest("user stop"); return; }
  const bool activity = !strcmp(s,"activity isolated");
  if (activity || !strcmp(s, "meter isolated")) {
    if (!ready || running) { Serial.println("ERR reset module or stop current test first"); return; }
    if (!initializeMode(true)) { status(); return; }
    sent = echoed = 0; started = millis(); running = true; pending = false;
    if (activity) {
      measuring = true;
      const bool counted = measureRxActivity(pumpActivity,
        "ISOLATED module output test; keep motor CANH/CANL physically disconnected.");
      const bool outputOK = running && echoed > 0;
      Serial.printf("METER_ACTIVITY counting_ok=%u output_ok=%u sent=%lu echo=%lu\n",
        counted, outputOK, static_cast<unsigned long>(sent), static_cast<unsigned long>(echoed));
      measuring = false;
      if (running) stopTest("10 s RXD activity test complete");
      else status();
      Serial.println("METER_ACTIVITY echo is internal; only measured RXD edges validate the external probe path. Nonzero edges do not verify 4 Mbps or the motor.");
      return;
    }
    Serial.println("METER ON for 30 s: isolated module only. Measure averaged H-GND/L-GND, then stop.");
    return;
  }
  Serial.println("Commands: status | clock | meter isolated | activity isolated | stop. DISCONNECT motor CANH/CANL before either output test.");
}
void setup() {
  Serial.begin(115200); delay(300);
  SPI.begin(config::SCK, config::MISO, config::MOSI, config::CS);
  pinMode(config::CS, OUTPUT); digitalWrite(config::CS, HIGH);
  Serial.println("METER BENCH FIRMWARE: startup idle. Motor CANH/CANL MUST be physically disconnected for output test.");
  initializeMode(false);
  status();
}
void serviceMeter() {
  if (running) {
    if (millis() - started >= bench::METER_LIMIT_MS) stopTest("30 s deadline");
    else if (can.currentOperationMode() != ACAN2517FDSettings::ExternalLoopBack) stopTest("unexpected mode");
    else {
      CANFDMessage m;
      if (can.receive(m)) {
        bool valid = pending && !m.ext && m.id == 0x123 && m.type == CANFDMessage::CAN_DATA && m.len == 8;
        for (unsigned i = 0; i < m.len && i < 8; ++i) valid = valid && m.data[i] == 0;
        if (!valid) stopTest("unexpected internal echo");
        else { ++echoed; pending = false; }
      }
      if (running && pending && millis() - pendingAt >= 200) stopTest("internal echo timeout");
      if (running && !pending) {
        m = CANFDMessage(); m.id = 0x123; m.type = CANFDMessage::CAN_DATA; m.len = 8;
        if (!can.tryToSend(m)) stopTest("TX rejected");
        else { ++sent; pending = true; pendingAt = millis(); }
      }
    }
  }
}
void pollSerial() {
  static char line[32]; static unsigned used = 0; static bool overflow = false;
  for (unsigned n = 0; n < 64 && Serial.available(); ++n) {
    const char c = char(Serial.read());
    if (c == '!') { stopTest("user !"); used = 0; overflow = false; }
    else if (c == '\n') {
      line[used] = '\0';
      const bool rejected = overflow;
      used = 0; overflow = false;
      if (!rejected) command(line); else Serial.println("ERR line too long");
    } else if (c != '\r') {
      if (used < sizeof(line)-1) line[used++] = c; else overflow = true;
    }
  }
}
void loop() { serviceMeter(); pollSerial(); delay(1); }
