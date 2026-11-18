#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FD.h>
#include "config.h"
#include "can_settings.h"
#include <cstring>

// Dedicated firmware: NEVER switches to NormalFD or sends onto the external bus.
ACAN2517FD can(config::CS, SPI, config::INT);
static_assert(config::OSCILLATOR_MHZ == 20 || config::OSCILLATOR_MHZ == 40,
              "Select the actual CAN controller oscillator");
uint32_t initError = 0;
unsigned index_ = 0, passed = 0;
bool waiting = false, done = false, ok = false;
uint32_t sentAt = 0;
CANFDMessage expected;
const char *failure = "none";

void report() {
  Serial.printf("LOOPBACK %s init=0x%08lX passed=%u/3 OSC=%luMHz mode=%u INT_pin=%d INT_level=%d reason=%s\n",
    done ? (ok ? "PASS" : "FAIL") : "RUNNING", static_cast<unsigned long>(initError), passed,
    static_cast<unsigned long>(config::OSCILLATOR_MHZ),
    initError == 0 ? static_cast<unsigned>(can.currentOperationMode()) : 255U,
    config::INT, digitalRead(config::INT), failure);
  Serial.println("Scope: local SPI/controller/interrupt data path only; external transceiver, CAN wiring, motor and absolute bit rate are NOT verified");
}
void fail(const char *reason) {
  failure = reason; done = true; ok = false; waiting = false; report();
}
void setup() {
  Serial.begin(115200); delay(300);
  SPI.begin(config::SCK, config::MISO, config::MOSI, config::CS);
  auto settings = makeCanSettings(config::OSCILLATOR_MHZ, true);
  settings.mRequestedMode = ACAN2517FDSettings::InternalLoopBack;
  // Test both the 8-byte control TXQ and the 12/20-byte FD payload data paths.
  settings.mControllerTransmitFIFOPayload = ACAN2517FDSettings::PAYLOAD_20;
  ACAN2517FDFilters filters;
  filters.appendPassAllFilter(nullptr);
  initError = can.begin(settings, [] { can.isr(); }, filters);
  Serial.println("INTERNAL LOOPBACK ONLY: TXCAN held recessive; type result or diag to repeat the result");
  if (initError) fail("CAN initialization failed");
  else if (can.currentOperationMode() != ACAN2517FDSettings::InternalLoopBack)
    fail("controller is not in internal loopback mode; no test transmitted");
}
void loop() {
  // Run once; result can be retrieved after opening the serial monitor late.
  if (!done) {
    if (!waiting) {
      expected = CANFDMessage();
      expected.id = 0x321 + index_;
      expected.len = index_ == 0 ? 8 : (index_ == 1 ? 12 : 20);
      expected.idx = index_ == 0 ? 255 : 0;
      expected.type = CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH;
      for (unsigned i = 0; i < expected.len; ++i)
        expected.data[i] = static_cast<uint8_t>(0xA5U ^ (i * 37U) ^ index_);
      if (can.currentOperationMode() != ACAN2517FDSettings::InternalLoopBack)
        fail("unexpected mode; no test transmitted");
      else if (!can.tryToSend(expected)) fail("TX queue rejected test frame");
      else { waiting = true; sentAt = millis(); }
    }
    if (waiting) {
      CANFDMessage received;
      if (can.receive(received)) {
        if (received.id != expected.id || received.ext || received.type != expected.type ||
            received.len != expected.len || memcmp(received.data, expected.data, expected.len))
          fail("loopback payload/format mismatch");
        else {
          ++passed; ++index_; waiting = false;
          if (passed == 3) { done = true; ok = true; report(); }
        }
      } else if (millis() - sentAt >= 300) {
        // Do not poll here: an unwired INT must not be hidden by a polling fallback.
        fail("receive timeout: check INT wiring/pin, SPI stability and controller");
      }
    }
  }
  static char line[16]; static unsigned used = 0; static bool overflow = false;
  for (unsigned n = 0; n < 32 && Serial.available(); ++n) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      line[used] = '\0';
      if (!overflow && (!strcmp(line, "result") || !strcmp(line, "diag") || !strcmp(line, "status"))) report();
      else Serial.println("Commands: result | diag | status. Reset ESP32 to rerun internal loopback.");
      used = 0; overflow = false;
    } else if (c != '\r') {
      if (used < sizeof(line) - 1) line[used++] = c;
      else overflow = true;
    }
  }
  delay(1);
}
