#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FD.h>
#include "config.h"
#include "bench_settings.h"
#include "clock_probe.h"
#include "rx_activity.h"
#include <cstring>

// Receive/ACK only. There is intentionally NO call to tryToSend in this firmware.
ACAN2517FD can(config::CS, SPI, config::INT);
bool initialized = false, ready = false, scanning = false, faulted = false;
bool matched = false, dataMatched = false;
unsigned profile = 0;
uint32_t initError = 0, entered = 0, frames = 0, lastRx = 0;
uint32_t brsFrames = 0;
CANFDMessage lastFrame;
const char *result = "waiting at documented 1M/4M profile";

void showProfile() {
  const auto &p = bench::PROFILES[profile];
  Serial.printf("RECEIVER fw=2 nominal=%lu data=%lu ISO=1 mode=%u rx=%lu FD_BRS_rx=%lu scanning=%u result=%s\n",
    static_cast<unsigned long>(p.nominal), static_cast<unsigned long>(p.nominal * uint8_t(p.factor)),
    ready ? unsigned(can.currentOperationMode()) : 255U, static_cast<unsigned long>(frames),
    static_cast<unsigned long>(brsFrames), scanning, result);
}
bool selectProfile(unsigned i) {
  if (i >= bench::PROFILE_COUNT) return false;
  if (faulted) { Serial.println("ERR reset ESP32/module before retrying initialization"); return false; }
  scanning = false; ready = false;
  if (initialized && !can.end()) { faulted = true; Serial.println("ERR controller reset failed; power cycle module"); return false; }
  initialized = false; profile = i; frames = brsFrames = 0; lastRx = 0;
  matched = dataMatched = false;
  auto settings = bench::receiverSettings(config::OSCILLATOR_MHZ, profile);
  ACAN2517FDFilters filters; filters.appendPassAllFilter(nullptr);
  initError = can.begin(settings, [] { can.isr(); }, filters);
  initialized = initError == 0;
  ready = initialized && can.currentOperationMode() == ACAN2517FDSettings::RestrictedOperation;
  entered = millis();
  Serial.printf("RECEIVER init=0x%08lX OSC=%luMHz ", static_cast<unsigned long>(initError),
    static_cast<unsigned long>(config::OSCILLATOR_MHZ)); showProfile();
  if (!ready) {
    faulted = true;
    if (initialized) { can.end(); initialized = false; }
    Serial.println("ERR expected RestrictedOperation mode=7; reset ESP32/module before retry");
  }
  return ready;
}
void showLast() {
  showProfile();
  if (!frames) { Serial.println("No validated frame. This does NOT identify an absent motor or a correct baud rate."); return; }
  Serial.printf("LAST_RX age_ms=%lu id=0x%lX ext=%u type=%u len=%u data=",
    static_cast<unsigned long>(millis()-lastRx), static_cast<unsigned long>(lastFrame.id),
    lastFrame.ext, unsigned(lastFrame.type), lastFrame.len);
  for (unsigned i = 0; i < lastFrame.len && i < 64; ++i) Serial.printf("%02X ", lastFrame.data[i]);
  Serial.println();
}
void drainFrames(bool quiet) {
  if (!ready) return;
  CANFDMessage m;
  for (unsigned n=0;n<32 && can.receive(m);++n) {
    lastFrame=m; lastRx=millis(); ++frames;
    if (m.type==CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH) ++brsFrames;
    if (!quiet && frames<=3) showLast();
  }
}
void drainForActivity() { drainFrames(true); }
void command(char *s) {
  if (!strcmp(s,"status") || !strcmp(s,"diag") || !strcmp(s,"result")) { showLast(); return; }
  if (!strcmp(s,"clock")) {
    if (scanning) Serial.println("ERR stop scan before measuring CLKO");
    else if (ready) measureControllerClock();
    else Serial.println("ERR controller not ready");
    return;
  }
  if (!strcmp(s,"activity")) {
    if (!ready || scanning || can.currentOperationMode()!=ACAN2517FDSettings::RestrictedOperation) {
      Serial.println("ERR activity needs ready receiver mode=7 with scan stopped"); return;
    }
    const uint32_t before=frames;
    measureRxActivity(drainForActivity);
    Serial.printf("RX_ACTIVITY decoded_frames_during_window=%lu\n",static_cast<unsigned long>(frames-before));
    showLast(); return;
  }
  if (!strcmp(s,"scan")) {
    result = "scanning bounded candidate list";
    scanning = selectProfile(0); return;
  }
  if (!strcmp(s,"listen")) { result = "documented 1M/4M profile"; selectProfile(0); return; }
  if (!strcmp(s,"stop")) { scanning = false; result = "scan stopped; receiver stays at current rate"; showLast(); return; }
  Serial.println("Commands: listen | scan | result | clock | activity | stop. No motor enable/stop/target commands exist here.");
}
void setup() {
  Serial.begin(115200); delay(300);
  SPI.begin(config::SCK, config::MISO, config::MOSI, config::CS);
  Serial.println("RECEIVE/ACK ONLY: no Data/Remote/Error/Overload frames. Motor may be connected; no enable command sent.");
  selectProfile(0);
}
void loop() {
  if (ready) {
    if (can.currentOperationMode() != ACAN2517FDSettings::RestrictedOperation) {
      ready = scanning = false; faulted = true;
      can.end(); initialized = false;
      Serial.println("ERR unexpected mode; controller reset, scan stopped");
    } else {
      drainFrames(false);
      if (frames >= 3 && (!matched || (!dataMatched && brsFrames >= 3))) {
        scanning = false;
        matched = true; dataMatched = brsFrames >= 3;
        result = brsFrames >= 3 ? "HIT: validated FD+BRS frames at this profile" :
                                "HIT: compatible profile; data rate NOT verified without FD+BRS frames";
        showLast();
      } else if (scanning && millis()-entered >= bench::PROFILE_MS) {
        if (profile+1 < bench::PROFILE_COUNT) {
          const unsigned next = profile+1; scanning = selectProfile(next);
        } else { scanning = false; result = "NO_HIT; holding last rate, not proof of hardware failure"; showLast(); }
      }
    }
  }
  static char line[24]; static unsigned used=0; static bool overflow=false;
  for (unsigned n = 0; n < 64 && Serial.available(); ++n) {
    const char c=char(Serial.read());
    if (c=='\n') {
      line[used]='\0';
      if (!overflow) command(line); else Serial.println("ERR line too long");
      used=0; overflow=false;
    } else if (c!='\r') { if (used<sizeof(line)-1) line[used++]=c; else overflow=true; }
  }
  delay(1);
}
