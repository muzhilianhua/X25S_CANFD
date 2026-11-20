#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FD.h>
#include <controller.h>
#include "config.h"
#include "can_settings.h"
#include "can_diagnostics.h"
#include "nonblocking_log.h"
#include <cerrno>
#include <cstdlib>
#include <cstring>

static_assert(config::NODE >= 1 && config::NODE <= 60, "VAXOR node must be 1..60");
static_assert(config::OSCILLATOR_MHZ == 20 || config::OSCILLATOR_MHZ == 40,
              "Select the actual 20/40 MHz crystal fitted on the CAN FD module");

ACAN2517FD can(config::CS, SPI, config::INT);
bool canReady = false;
uint32_t txCount = 0, rxCount = 0, rejectedRx = 0, txRejected = 0;
uint32_t busRxCount = 0, canInitError = 0;
CANFDMessage lastBusFrame;
NonBlockingLog<> logOutput;

class CanTransport final : public vaxor::Transport {
  bool send(const vaxor::Frame &f) override {
    if (!canReady) return false;
    // Diagnostic firmware may only request stop; never enable, zero or set targets.
    if (config::DIAGNOSTIC_RX && (f.id != vaxor::controlId(config::NODE) ||
        f.len != 8 || f.data[0] != 0 || f.data[1] != 0)) return false;
    CANFDMessage m;
    m.id = f.id; m.ext = false;
    m.type = CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH;
    m.len = f.len;
    memcpy(m.data, f.data, f.len);
    // Stop/control frames use a separate hardware TXQ with higher priority.
    m.idx = f.id == vaxor::controlId(config::NODE) ? 255 : 0;
    const bool ok = can.tryToSend(m);
    if (ok) ++txCount; else ++txRejected;
    return ok;
  }
} transport;

vaxor::Limits makeLimits() {
  vaxor::Limits l;
  l.targetDeg = config::MAX_TARGET_DELTA_DEG; l.travelDeg = config::MAX_TRAVEL_DEG;
  l.commandRpm = config::MAX_COMMAND_RPM; l.feedbackRpm = config::MAX_FEEDBACK_RPM;
  l.feedforwardA = config::MAX_FEEDFORWARD_A; l.feedbackA = config::MAX_FEEDBACK_A;
  l.kp = config::MAX_KP; l.kd = config::MAX_KD;
  l.maxTestMs = config::MAX_TEST_MS; l.sessionMs = config::SESSION_MS;
  l.feedbackMs = config::FEEDBACK_TIMEOUT_MS; l.transitionMs = config::TRANSITION_TIMEOUT_MS;
  l.periodMs = config::PERIOD_MS;
  return l;
}
vaxor::Controller motor(config::NODE, transport, makeLimits());
bool streaming = false;
vaxor::Stage reportedStage = vaxor::Stage::Idle;

// Per-frame trace: every accepted reply/status frame from target start until
// TRACE_TAIL_MS after the stop is confirmed (captures release spring-back).
// Producer-side only: lines are queued; overflow is counted, never blocks control.
constexpr uint32_t TRACE_TAIL_MS = 500;
// Trace lines never fill the last 1 KiB, so STAT/TEST/ERR and TRACE_END still fit.
constexpr size_t TRACE_HEADROOM = 1024;
bool tracing = false, traceOpen = false;
uint32_t traceLastActive = 0, traceLines = 0, traceDropped = 0, traceDropBase = 0;

const char *modeName(vaxor::Mode m) {
  switch (m) {
  case vaxor::Mode::Mit: return "mit";
  case vaxor::Mode::Speed: return "speed";
  case vaxor::Mode::Position: return "pos";
  }
  return "?";
}
void printFeedbackSample(const vaxor::FeedbackSample &sample, bool status, uint32_t now) {
  const unsigned id = status ? vaxor::statusId(config::NODE) : vaxor::replyId(config::NODE);
  const char *source = status ? "status" : "reply";
  if (!sample.seen) {
    logOutput.printf("FB,%lu,%s,id=0x%03X,seen=0,seq=0,fresh=0,rx_ms=NA,age_ms=NA,"
                  "p_counts=NA,p_deg=NA,rpm=NA,A=NA,raw=NA\n",
                  static_cast<unsigned long>(now), source, id);
    return;
  }
  // One bounded snapshot per source, not printing every 200 Hz reply from the RX loop.
  char raw[41]{};
  constexpr char hex[] = "0123456789ABCDEF";
  for (unsigned i = 0; i < sample.raw.len && i < sizeof(sample.raw.data); ++i) {
    raw[2*i] = hex[sample.raw.data[i] >> 4];
    raw[2*i+1] = hex[sample.raw.data[i] & 15];
  }
  logOutput.printf("FB,%lu,%s,id=0x%03X,seen=1,seq=%lu,fresh=%u,rx_ms=%lu,age_ms=%lu,"
                "p_counts=%ld,p_deg=%.6f,rpm=%.2f,A=%.4f,raw=%s\n",
    static_cast<unsigned long>(now), source, id, static_cast<unsigned long>(sample.count),
    sample.fresh(now, config::FEEDBACK_TIMEOUT_MS), static_cast<unsigned long>(sample.rxMs),
    static_cast<unsigned long>(sample.age(now)), static_cast<long>(sample.value.position),
    vaxor::protocolDegrees(sample.value.position), sample.value.rpm, sample.value.current, raw);
}
void printFeedback(uint32_t now) {
  printFeedbackSample(motor.replySample(), false, now);
  printFeedbackSample(motor.statusSample(), true, now);
}
void printStatus() {
  const uint32_t now = millis();
  const auto &s = motor.status(); const auto &m = motor.measurement();
  const auto &latest = m.isStatus ? motor.statusSample() : motor.replySample();
  const char *source = latest.seen ? (m.isStatus ? "status" : "reply") : "none";
  logOutput.printf("STAT,%lu,%s,%s,fresh=%u,status_seen=%u,age_ms=%lu,p_deg=%.6f,rpm=%.2f,A=%.4f,"
                "fault=0x%08lX,state=%u,mode=%s,type=%u,Vraw=0x%04X,"
                "tx=%lu,rx=%lu,rx_reject=%lu,tx_reject=%lu,reason=%s,meas_src=%s,log_drop=%lu\n",
                static_cast<unsigned long>(now), vaxor::stageName(motor.stage()),
                modeName(motor.selected()), motor.fresh(now), motor.hasStatus(),
                static_cast<unsigned long>(motor.statusAge(now)), vaxor::protocolDegrees(m.position),
                m.rpm, m.current, static_cast<unsigned long>(s.fault), s.state,
                modeName(s.mode), s.motorType, s.voltageRaw,
                static_cast<unsigned long>(txCount), static_cast<unsigned long>(rxCount),
                static_cast<unsigned long>(rejectedRx), static_cast<unsigned long>(txRejected), motor.reason(), source, static_cast<unsigned long>(logOutput.dropped()));
  if (!motor.hasStatus()) logOutput.println("STATUS_UNKNOWN: state/mode/type/fault/Vraw are defaults; no valid status received");
  printFeedback(now);
}
void closeTrace(uint32_t now) {
  logOutput.printf("TRACE_END,%lu,lines=%lu,trace_drop=%lu,log_drop=%lu\n",
                   static_cast<unsigned long>(now), static_cast<unsigned long>(traceLines),
                   static_cast<unsigned long>(traceDropped),
                   static_cast<unsigned long>(logOutput.dropped() - traceDropBase));
  traceOpen = false;
}
void updateTraceWindow(uint32_t now) {
  const bool active = tracing && (motor.testing() || motor.stage() == vaxor::Stage::Stopping);
  if (active) {
    if (!traceOpen) {
      traceOpen = true; traceLines = traceDropped = 0; traceDropBase = logOutput.dropped();
      logOutput.printf("TRACE_BEGIN,%lu,%s,anchor_deg=%.6f,fields=rx_ms|src|p_deg|rpm|A\n",
                       static_cast<unsigned long>(now), modeName(motor.selected()),
                       vaxor::protocolDegrees(motor.anchor()));
    }
    traceLastActive = now;
  } else if (traceOpen && (!tracing || now - traceLastActive >= TRACE_TAIL_MS)) {
    closeTrace(now);
  }
}
void traceFrame(const vaxor::Frame &f, uint32_t rxMs) {
  if (logOutput.pending() > logOutput.capacity() - TRACE_HEADROOM) { ++traceDropped; return; }
  const bool status = f.id == vaxor::statusId(config::NODE);
  const auto &v = (status ? motor.statusSample() : motor.replySample()).value;
  if (logOutput.printf("T,%lu,%c,%.3f,%.1f,%.4f\n", static_cast<unsigned long>(rxMs),
                       status ? 's' : 'r', vaxor::protocolDegrees(v.position), v.rpm, v.current))
    ++traceLines;
}
// One line per stop: extremes over every accepted frame of the test, plus the
// exact frame that tripped a current/speed limit (STAT may show a later frame).
void printTestSummary() {
  const auto &p = motor.peaks(); const auto &t = motor.tripSample();
  logOutput.printf("TEST,%lu,%s,samples=%lu,peak_rpm=%.1f,peak_A=%.4f,peak_delta_deg=%.3f,"
                   "trip=%u,trip_src=%s,trip_rpm=%.1f,trip_A=%.4f,trip_delta_deg=%.3f,reason=%s\n",
                   static_cast<unsigned long>(millis()), modeName(motor.selected()),
                   static_cast<unsigned long>(p.samples), p.rpm, p.current, p.deltaDeg,
                   static_cast<unsigned>(t.valid), t.valid ? (t.isStatus ? "status" : "reply") : "none",
                   t.rpm, t.current, t.deltaDeg, motor.reason());
}
void printDiagnostics() {
  logOutput.printf("CAN init=0x%08lX ready=%u node=%u OSC=%luMHz RX_scope=%s "
                "SCK=%d MOSI=%d MISO=%d CS=%d INT=%d INT_level=%d bus_rx=%lu\n",
    static_cast<unsigned long>(canInitError), canReady, config::NODE,
    static_cast<unsigned long>(config::OSCILLATOR_MHZ), config::DIAGNOSTIC_RX ? "all" : "node-only",
    config::SCK, config::MOSI, config::MISO, config::CS, config::INT, digitalRead(config::INT),
    static_cast<unsigned long>(busRxCount));
  if (!canReady) { logOutput.println("ERR CAN init failed; check SPI/module wiring and supply"); return; }
  const uint32_t trec = can.errorCounters(), d0 = can.diagInfos(0), d1 = can.diagInfos(1);
  const auto d = decodeCanDiagnostics(trec, d1);
  logOutput.printf("CAN TREC=0x%08lX BDIAG0=0x%08lX BDIAG1=0x%08lX RX_overflow=%u mode=%u\n",
    static_cast<unsigned long>(trec), static_cast<unsigned long>(d0), static_cast<unsigned long>(d1),
    can.hardwareReceiveBufferOverflowCount(), static_cast<unsigned>(can.currentOperationMode()));
  logOutput.printf("CAN REC=%u TEC=%u TX_passive=%u RX_passive=%u bus_off=%u "
                "no_ACK_seen=%u nominal_error_seen=%u data_error_seen=%u DLC_mismatch_seen=%u\n",
    d.rec, d.tec, d.txPassive, d.rxPassive, d.busOff, d.noAck, d.nominalError, d.dataError, d.dlcMismatch);
  if (busRxCount) {
    logOutput.printf("LAST_RX id=0x%lX ext=%u type=%u len=%u data=",
      static_cast<unsigned long>(lastBusFrame.id), lastBusFrame.ext,
      static_cast<unsigned>(lastBusFrame.type), lastBusFrame.len);
    for (unsigned i = 0; i < lastBusFrame.len && i < 64; ++i) logOutput.printf("%02X ", lastBusFrame.data[i]);
    logOutput.println();
  }
  logOutput.println("DIAG: queued TX is not proof of ACK; *_seen flags record past errors, not their cause");
}
void help() {
  logOutput.println(
    "X25S CAN FD / manual V20260204 / MCP2517FD or MCP2518FD REQUIRED\n"
    "MCP2515 is incompatible. Protocol degrees/rpm; shaft reference unconfirmed.\n"
    "Telemetry split-feedback-v1: STAT + independent FB reply/status snapshots\n"
    "help | status | feedback | diag | stream on|off | trace on|off | stop | ! | clear\n"
    "feedback             : latest reply/status values, RX times, ages, counts and raw bytes\n"
    "stream on            : STAT + both FB sources every 100 ms; not a full-frame capture\n"
    "mode mit|pos|speed   : stop + switch; wait IDLE with selected mode\n"
    "arm                  : stop -> seed -> run confirmation; wait ARMED\n"
    "mit <delta_deg> <rpm> <kp> <kd> <ff_A> <ms>\n"
    "pos <delta_deg> <rpm_field> <ms>  : speed-limit meaning NOT confirmed\n"
    "speed <rpm> <ms>\n"
    "demo                 : one short test in the currently ARMED mode\n"
    "Each target ends by STOP; each arm expires after 10 s. No auto restart.\n"
    "delta_deg is relative to the position captured on arm, not the last target.\n"
    "No zeroing/calibration command is exposed. Emergency stop must cut motor power.");
}
bool number(const char *s, double &v) {
  char *end = nullptr; errno = 0; v = strtod(s, &end);
  return end != s && *end == '\0' && errno != ERANGE && std::isfinite(v);
}
bool duration(double d, uint32_t &ms) {
  if (d < 100 || d > config::MAX_TEST_MS || std::floor(d) != d) return false;
  ms = static_cast<uint32_t>(d); return true;
}
void command(char *line) {
  char *arg[10]{}; size_t n = 0; char *save = nullptr;
  for (char *t = strtok_r(line, " \t\r", &save); t; t = strtok_r(nullptr, " \t\r", &save)) {
    if (n == 10) { logOutput.println("ERR too many arguments"); return; }
    arg[n++] = t;
  }
  if (!n) return;
  const uint32_t now = millis();
  const auto is = [&](const char *s) { return strcmp(arg[0], s) == 0; };
  if (is("help") && n == 1) { help(); return; }
  if (is("status") && n == 1) { printStatus(); return; }
  if (is("feedback") && n == 1) { printFeedback(now); return; }
  if (is("diag") && n == 1) {
    printDiagnostics(); return;
  }
  if (is("stream") && n == 2) {
    if (!strcmp(arg[1], "on")) streaming = true;
    else if (!strcmp(arg[1], "off")) streaming = false;
    else { logOutput.println("ERR stream on|off"); return; }
    logOutput.println("OK"); return;
  }
  if (is("trace") && n == 2) {
    if (!strcmp(arg[1], "on")) tracing = true;
    else if (!strcmp(arg[1], "off")) tracing = false;
    else { logOutput.println("ERR trace on|off"); return; }
    logOutput.println(tracing ? "OK trace armed; per-frame T lines during each test + 500 ms tail"
                              : "OK trace off"); return;
  }
  if ((is("stop") || is("!")) && n == 1) { motor.stop(now); logOutput.println("STOP requested; await state=3"); return; }
  if (is("clear") && n == 1) {
    logOutput.println(motor.clear(now) ? "OK cleared; remains stopped" : "ERR need fresh healthy STOPPED status"); return;
  }
  if (config::DIAGNOSTIC_RX) {
    logOutput.println("ERR diagnostic firmware: observation/stop only; motion and mode changes disabled"); return;
  }
  if (is("mode") && n == 2) {
    vaxor::Mode mode;
    if (!strcmp(arg[1], "mit")) mode = vaxor::Mode::Mit;
    else if (!strcmp(arg[1], "pos")) mode = vaxor::Mode::Position;
    else if (!strcmp(arg[1], "speed")) mode = vaxor::Mode::Speed;
    else { logOutput.println("ERR mode mit|pos|speed"); return; }
    logOutput.println(motor.mode(mode, now) ? "OK switching; await IDLE" : "ERR stop first; need fresh healthy X25 status"); return;
  }
  if (is("arm") && n == 1) {
    logOutput.println(motor.arm(now) ? "OK arming; await ARMED" : "ERR need IDLE, selected mode, healthy STOPPED X25"); return;
  }
  vaxor::Target t; uint32_t ms = 0; double values[6]{};
  bool ok = false;
  if (is("demo") && n == 1) {
    ok = motor.targetAtDelta(motor.selected() == vaxor::Mode::Speed ? 0 : 1, t);
    if (motor.selected() == vaxor::Mode::Mit) { t.kp = .008; t.kd = 1; }
    if (motor.selected() == vaxor::Mode::Speed) t.rpm = 1;
    ms = 1000;
  } else if ((is("mit") && n == 7) || (is("pos") && n == 4) || (is("speed") && n == 3)) {
    for (size_t i = 1; i < n; ++i) {
      if (!number(arg[i], values[i - 1])) { logOutput.println("ERR expected finite numeric arguments"); return; }
    }
    if (is("mit") && motor.selected() == vaxor::Mode::Mit) {
      ok = motor.targetAtDelta(values[0], t) && duration(values[5], ms);
      t.rpm = values[1]; t.kp = values[2]; t.kd = values[3]; t.current = values[4];
    } else if (is("pos") && motor.selected() == vaxor::Mode::Position) {
      ok = motor.targetAtDelta(values[0], t) && duration(values[2], ms); t.rpm = values[1];
    } else if (is("speed") && motor.selected() == vaxor::Mode::Speed) {
      ok = motor.targetAtDelta(0, t) && duration(values[1], ms); t.rpm = values[0];
    }
  } else { logOutput.println("ERR unknown command/argument count; type help"); return; }
  logOutput.println(ok && motor.setTarget(t, ms, now) ? "OK test started; automatic STOP at end"
                                                : "ERR need ARMED, matching mode and values within config limits");
}

void readSerial() {
  static char line[160]; static size_t used = 0; static bool overflow = false;
  // Bounded work prevents a continuous serial stream from starving motor.tick().
  for (unsigned i = 0; i < 64 && Serial.available(); ++i) {
    const char c = static_cast<char>(Serial.read());
    if (c == '!') { motor.stop(millis()); used = 0; overflow = false; continue; }
    if (c == '\n') {
      if (overflow) logOutput.println("ERR line too long; discarded");
      else {
        line[used] = '\0';
        if (used) logOutput.printf("CMD,%lu,%s\n", static_cast<unsigned long>(millis()), line);
        command(line);
      }
      used = 0; overflow = false;
    } else if (c != '\r' && !overflow) {
      if (used < sizeof(line) - 1) line[used++] = c;
      else { overflow = true; used = 0; }
    }
  }
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0); // No waiting for a host or a full USB TX buffer.
#endif
  delay(300); // Never wait indefinitely for a USB host.
  if (config::STOP_NC_PIN >= 0) pinMode(config::STOP_NC_PIN, INPUT_PULLUP);
  SPI.begin(config::SCK, config::MISO, config::MOSI, config::CS);
  const auto settings = makeCanSettings(config::OSCILLATOR_MHZ, config::DIAGNOSTIC_RX);
  ACAN2517FDFilters filters;
  if (config::DIAGNOSTIC_RX) filters.appendPassAllFilter(nullptr);
  else {
    filters.appendFrameFilter(kStandard, vaxor::replyId(config::NODE), nullptr);
    filters.appendFrameFilter(kStandard, vaxor::statusId(config::NODE), nullptr);
  }
  const uint32_t error = can.begin(settings, [] { can.isr(); }, filters);
  canInitError = error;
  canReady = error == 0;
  logOutput.printf("CAN init=0x%08lX node=%u OSC=%luMHz arbitration=%lu data=%lu sample=%lu%%/%lu%%\n",
    static_cast<unsigned long>(error), config::NODE, static_cast<unsigned long>(config::OSCILLATOR_MHZ),
    static_cast<unsigned long>(settings.actualArbitrationBitRate()),
    static_cast<unsigned long>(settings.actualDataBitRate()),
    static_cast<unsigned long>(settings.arbitrationSamplePointFromBitStart()),
    static_cast<unsigned long>(settings.dataSamplePointFromBitStart()));
  help();
  if (config::DIAGNOSTIC_RX) logOutput.println("DIAGNOSTIC: all-ID receive, mode/enable/motion commands disabled");
  logOutput.println("Boot: observing only. Type stop to explicitly request motor stop.");
}

void checkStopSwitch() {
  if (config::STOP_NC_PIN >= 0 && digitalRead(config::STOP_NC_PIN) != LOW)
    motor.trip("NC stop switch open", millis());
}
void loop() {
  // Enforce deadlines before queued traffic can refresh the last measurements.
  checkStopSwitch();
  motor.checkSafety(millis());
  if (canReady) {
    CANFDMessage m;
    for (unsigned i = 0; i < 32 && can.receive(m); ++i) {
      ++busRxCount; lastBusFrame = m;
      vaxor::Frame f;
      if (m.ext || m.type != CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH || m.len > sizeof(f.data)) {
        ++rejectedRx; continue;
      }
      f.id = m.id; f.len = m.len; memcpy(f.data, m.data, m.len);
      if (!m.rxTimestampValid) { motor.trip("missing RX timestamp", millis()); ++rejectedRx; continue; }
      if (motor.receive(f, millis(), m.rxMillis)) {
        ++rxCount;
        if (traceOpen) traceFrame(f, m.rxMillis);
      } else ++rejectedRx;
    }
  }
  readSerial();
  checkStopSwitch();
  motor.tick(millis());
  if (motor.stage() != reportedStage) {
    reportedStage = motor.stage(); printStatus();
    if (reportedStage == vaxor::Stage::Stopping) printTestSummary();
  }
  updateTraceWindow(millis());
  static uint32_t lastPrint = 0;
  if (streaming && millis() - lastPrint >= 100) { lastPrint = millis(); printStatus(); }
  logOutput.pump(Serial); // Bounded output only after protection and command handling.
  delay(1);
}
