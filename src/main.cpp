#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FD.h>
#include <Preferences.h>
#include <apps.h>
#include <controller.h>
#include "config.h"
#include "param_table.h"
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
bool canReady = false, canEverReady = false, canCheckDue = false;
uint32_t txCount = 0, rxCount = 0, rejectedRx = 0, txRejected = 0;
uint32_t busRxCount = 0, canInitError = 0, canResets = 0, lastCanCheck = 0;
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
    if (ok) ++txCount; else { ++txRejected; canCheckDue = true; }
    return ok;
  }
} transport;

// Runtime parameters (NVS-backed, each capped by config.h). Defined before the
// controller so its initial limits come from the same table.
params::Set paramSet(params::TABLE, params::VERSION, params::rule);
const char *paramSource = "defaults";
vaxor::Limits makeLimits() { return params::limits(paramSet); }
vaxor::Controller motor(config::NODE, transport, makeLimits());

// On-board control examples; at most one runs as the controller's live source.
vaxor::ServoApp servoApp;
vaxor::TorqueApp torqueApp;
vaxor::AdmittanceApp admitApp;
vaxor::App *activeApp = nullptr;

// Host link state: request id of the command being handled, telemetry cadence.
const char *requestId = nullptr;
uint32_t tlmPeriodMs = 0, lastTlm = 0, tlmSeq = 0, tlmDropped = 0;
constexpr size_t TLM_HEADROOM = 2048; // keep room for ACK/PARAM/STAT replies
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
                "tx=%lu,rx=%lu,rx_reject=%lu,tx_reject=%lu,reason=%s,meas_src=%s,log_drop=%lu,"
                "cause=%s,stop_ok=%u,can_reset=%lu\n",
                static_cast<unsigned long>(now), vaxor::stageName(motor.stage()),
                modeName(motor.selected()), motor.fresh(now), motor.hasStatus(),
                static_cast<unsigned long>(motor.statusAge(now)), vaxor::protocolDegrees(m.position),
                m.rpm, m.current, static_cast<unsigned long>(s.fault), s.state,
                modeName(s.mode), s.motorType, s.voltageRaw,
                static_cast<unsigned long>(txCount), static_cast<unsigned long>(rxCount),
                static_cast<unsigned long>(rejectedRx), static_cast<unsigned long>(txRejected), motor.reason(), source, static_cast<unsigned long>(logOutput.dropped()),
                motor.cause(), motor.stopConfirmed(), static_cast<unsigned long>(canResets));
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
                "SCK=%d MOSI=%d MISO=%d CS=%d INT=%d INT_level=%d bus_rx=%lu can_reset=%lu\n",
    static_cast<unsigned long>(canInitError), canReady, config::NODE,
    static_cast<unsigned long>(config::OSCILLATOR_MHZ), config::DIAGNOSTIC_RX ? "all" : "node-only",
    config::SCK, config::MOSI, config::MISO, config::CS, config::INT, digitalRead(config::INT),
    static_cast<unsigned long>(busRxCount), static_cast<unsigned long>(canResets));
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
bool number(const char *s, double &v) {
  char *end = nullptr; errno = 0; v = strtod(s, &end);
  return end != s && *end == '\0' && errno != ERANGE && std::isfinite(v);
}
bool duration(double d, uint32_t &ms) {
  if (d < 100 || d > config::MAX_TEST_MS || std::floor(d) != d) return false;
  ms = static_cast<uint32_t>(d); return true;
}
// ---------- host link (GUI) ----------
// With a "#id" prefix every command ends in exactly one ACK line; without it the
// human-readable message is printed as before.
void reply(bool ok, const char *msg) {
  if (requestId) logOutput.printf("ACK,%s,%s,%s\n", requestId, ok ? "OK" : "ERR", msg);
  else logOutput.println(msg);
}
void replyDone() { if (requestId) reply(true, "OK"); }
bool motorQuiet() {
  return motor.stage() == vaxor::Stage::Idle || motor.stage() == vaxor::Stage::Fault;
}
void printParam(size_t i) {
  const vaxor::ParamDef &d = paramSet.def(i);
  logOutput.printf("PARAM,%u,%s,%.6g,%.6g,%.6g,%.6g,%s,%u\n", static_cast<unsigned>(i), d.name,
                   paramSet.get(i), d.min, d.max, d.def, d.unit, static_cast<unsigned>(d.integer));
}
void applyParams() {
  motor.setLimits(params::limits(paramSet));
}
void loadParams() {
  Preferences prefs;
  if (!prefs.begin(config::NVS_NAMESPACE, true)) { paramSource = "defaults"; return; }
  uint8_t blob[params::Set::BLOB_SIZE];
  const size_t len = prefs.getBytesLength("p");
  if (len == 0) paramSource = "defaults";
  else if (len != sizeof(blob)) paramSource = "defaults (stored size mismatch)";
  else {
    prefs.getBytes("p", blob, sizeof(blob));
    const char *why = paramSet.deserialize(blob, sizeof(blob));
    paramSource = why ? "defaults (stored set rejected)" : "nvs";
    if (why) logOutput.printf("PARAM_ERR,%s\n", why);
  }
  prefs.end();
}
bool saveParams() {
  uint8_t blob[params::Set::BLOB_SIZE];
  const size_t n = paramSet.serialize(blob, sizeof(blob));
  Preferences prefs;
  if (!n || !prefs.begin(config::NVS_NAMESPACE, false)) return false;
  const bool ok = prefs.putBytes("p", blob, n) == n;
  prefs.end();
  if (ok) paramSource = "nvs";
  return ok;
}
void paramCommand(char **arg, size_t n) {
  const auto sub = [&](const char *s) { return n >= 2 && strcmp(arg[1], s) == 0; };
  if (sub("list") && n == 2) {
    for (size_t i = 0; i < paramSet.size(); ++i) printParam(i);
    logOutput.printf("PARAM_END,%u,%s\n", static_cast<unsigned>(paramSet.size()), paramSource);
    replyDone(); return;
  }
  if (sub("get") && n == 3) {
    const int i = paramSet.find(arg[2]);
    if (i < 0) { reply(false, "ERR unknown parameter"); return; }
    printParam(size_t(i)); replyDone(); return;
  }
  if (sub("set") && n == 4) {
    const int i = paramSet.find(arg[2]); double v = 0;
    if (i < 0) { reply(false, "ERR unknown parameter"); return; }
    if (!motorQuiet()) { reply(false, "ERR parameters are locked while the motor is active"); return; }
    if (!number(arg[3], v)) { reply(false, "ERR expected a finite number"); return; }
    if (const char *why = paramSet.set(size_t(i), v)) {
      static char msg[96]; snprintf(msg, sizeof(msg), "ERR %s", why); reply(false, msg); return;
    }
    applyParams(); printParam(size_t(i)); reply(true, "OK parameter set (not saved)"); return;
  }
  if (sub("save") && n == 2) {
    if (!motorQuiet()) { reply(false, "ERR save only while IDLE or FAULT"); return; }
    const bool ok = saveParams();
    reply(ok, ok ? "OK saved to NVS" : "ERR NVS write failed"); return;
  }
  if (sub("reset") && n == 2) {
    if (!motorQuiet()) { reply(false, "ERR reset only while IDLE or FAULT"); return; }
    paramSet.resetDefaults(); applyParams(); paramSource = "defaults";
    reply(true, "OK defaults restored (not saved)"); return;
  }
  reply(false, "ERR param list|get <name>|set <name> <value>|save|reset");
}
vaxor::App *appByName(const char *name) {
  if (!strcmp(name, "servo")) return &servoApp;
  if (!strcmp(name, "torque")) return &torqueApp;
  if (!strcmp(name, "admit")) return &admitApp;
  return nullptr;
}
unsigned appCode(const vaxor::App *a) {
  return a == &servoApp ? 1 : a == &torqueApp ? 2 : a == &admitApp ? 3 : 0;
}
void appCommand(char **arg, size_t n, uint32_t now) {
  if (n == 3 && !strcmp(arg[2], "start")) {
    vaxor::App *app = appByName(arg[1]);
    if (!app) { reply(false, "ERR app servo|torque|admit"); return; }
    if (activeApp) { reply(false, "ERR an app is already running"); return; }
    params::configure(paramSet, servoApp, torqueApp, admitApp);
    app->start(params::env(paramSet));
    if (!motor.startLive(app, now)) { reply(false, "ERR need ARMED in MIT mode with fresh feedback and no test running"); return; }
    activeApp = app; reply(true, "OK app started; send hb at least every live.host_ms"); return;
  }
  if (n == 4 && !strcmp(arg[1], "set")) {
    double v = 0;
    if (!activeApp) { reply(false, "ERR no app running"); return; }
    if (!number(arg[3], v)) { reply(false, "ERR expected a finite number"); return; }
    const bool ok = activeApp->set(arg[2], v);
    reply(ok, ok ? "OK setpoint updated" : "ERR unknown key for this app"); return;
  }
  if (n == 2 && !strcmp(arg[1], "stop")) {
    motor.stop(now); activeApp = nullptr; reply(true, "STOP requested; await state=3"); return;
  }
  reply(false, "ERR app servo|torque|admit start | app set <key> <value> | app stop");
}
// Fixed-field integer telemetry; dropped (and counted) rather than delaying replies.
void emitTelemetry(uint32_t now) {
  ++tlmSeq;
  if (logOutput.pending() > logOutput.capacity() - TLM_HEADROOM) { ++tlmDropped; return; }
  // Freshest feedback: replies stop when no targets are sent (IDLE/FAULT), status keeps flowing.
  const auto &rs = motor.replySample(), &ss = motor.statusSample();
  const auto &r = rs.seen && (!ss.seen || int32_t(rs.rxMs - ss.rxMs) >= 0) ? rs.value
                  : ss.seen ? ss.value : motor.measurement();
  const vaxor::Target &t = motor.target();
  const bool armed = motor.stage() == vaxor::Stage::Armed;
  // Live runs report the controller's own (extrapolated, filtered) prediction.
  const double ipred = motor.run() == vaxor::Run::Live ? motor.lastPredicted()
                       : armed && motor.selected() == vaxor::Mode::Mit ? vaxor::predictedMitCurrent(t, r) : 0;
  const vaxor::AppEnv env = params::env(paramSet);
  const double tau = activeApp ? activeApp->tauEst() : r.current * env.nmPerAmp();
  const uint32_t flags = (motor.stage() == vaxor::Stage::Fault ? 1u : 0u) |
                         (motor.run() == vaxor::Run::Live ? 2u : 0u) | (tracing ? 4u : 0u) |
                         (activeApp ? activeApp->flags() << 8 : 0u);
  logOutput.printf("TLM,%lu,%lu,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%lu\n",
                   static_cast<unsigned long>(tlmSeq), static_cast<unsigned long>(now),
                   static_cast<unsigned>(motor.stage()), static_cast<unsigned>(motor.run()), appCode(activeApp),
                   static_cast<long>(r.position), std::lround(r.rpm * 10), std::lround(r.current * 1000),
                   static_cast<long>(t.position), std::lround(t.rpm * 10), std::lround(ipred * 1000),
                   std::lround(tau * 1000), static_cast<unsigned long>(flags), static_cast<long>(motor.anchor()),
                   static_cast<unsigned long>(tlmDropped));
}
void printInfo() {
  logOutput.printf("INFO,fw=x25s-host-v1,motor=%s,family=%s,node=%u,osc=%lu,params=%s,param_count=%u,type=%u,cal=%u,mode=%u\n",
                   config::MOTOR_NAME, vaxor::familyName(vaxor::FAMILY), config::NODE,
                   static_cast<unsigned long>(config::OSCILLATOR_MHZ), paramSource,
                   static_cast<unsigned>(paramSet.size()), motor.status().motorType, motor.status().calibration,
                   static_cast<unsigned>(motor.status().mode));
}
void help() {
  logOutput.println(
    "X25S CAN FD / manual V20260204 / MCP2517FD or MCP2518FD REQUIRED\n"
    "MCP2515 is incompatible. Protocol degrees/rpm; shaft reference unconfirmed.\n"
    "Telemetry split-feedback-v1: STAT + independent FB reply/status snapshots\n"
    "help | status | feedback | diag | info | stream on|off | trace on|off | stop | ! | clear\n"
    "Host link: optional '#<id> ' prefix -> one ACK,<id>,OK|ERR,<msg> line per command\n"
    "hb                   : host heartbeat (required during app runs, no echo)\n"
    "tlm 0|50|100         : TLM,seq,ms,stage,run,app,p,v10,i_mA,pdes,vdes10,ipred_mA,tau_mNm,flags,anchor,drops\n"
    "param list|get <name>|set <name> <value>|save|reset : runtime limits/models (save in IDLE/FAULT)\n"
    "app servo|torque|admit start : continuous MIT example, needs ARMED in mode mit\n"
    "app set goal|tau|x0 <value>  : output-side setpoint (deg / N*m / deg); app stop\n"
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
void dispatch(char **arg, size_t n) {
  const uint32_t now = millis();
  const auto is = [&](const char *s) { return strcmp(arg[0], s) == 0; };
  const auto answer = [](bool ok, const char *yes, const char *no) { reply(ok, ok ? yes : no); };
  if (is("hb") && n == 1) { motor.hostAlive(now); replyDone(); return; }
  if (is("help") && n == 1) { help(); replyDone(); return; }
  if (is("status") && n == 1) { printStatus(); replyDone(); return; }
  if (is("feedback") && n == 1) { printFeedback(now); replyDone(); return; }
  if (is("diag") && n == 1) { printDiagnostics(); replyDone(); return; }
  if (is("info") && n == 1) { printInfo(); replyDone(); return; }
  if (is("param") && n >= 2) { paramCommand(arg, n); return; }
  if (is("tlm") && n == 2) {
    double hz = 0;
    if (!number(arg[1], hz) || (hz != 0 && hz != 50 && hz != 100)) { reply(false, "ERR tlm 0|50|100"); return; }
    tlmPeriodMs = hz == 0 ? 0 : uint32_t(1000 / hz); reply(true, "OK"); return;
  }
  if (is("stream") && n == 2) {
    if (!strcmp(arg[1], "on")) streaming = true;
    else if (!strcmp(arg[1], "off")) streaming = false;
    else { reply(false, "ERR stream on|off"); return; }
    reply(true, "OK"); return;
  }
  if (is("trace") && n == 2) {
    if (!strcmp(arg[1], "on")) tracing = true;
    else if (!strcmp(arg[1], "off")) tracing = false;
    else { reply(false, "ERR trace on|off"); return; }
    reply(true, tracing ? "OK trace armed; per-frame T lines during each test + 500 ms tail" : "OK trace off"); return;
  }
  if ((is("stop") || is("!")) && n == 1) {
    motor.stop(now); activeApp = nullptr; reply(true, "STOP requested; await state=3"); return;
  }
  if (is("clear") && n == 1) {
    answer(motor.clear(now), "OK cleared; remains stopped", "ERR need fresh healthy STOPPED status"); return;
  }
  if (config::DIAGNOSTIC_RX) {
    reply(false, "ERR diagnostic firmware: observation/stop only; motion and mode changes disabled"); return;
  }
  if (is("app") && n >= 2) { appCommand(arg, n, now); return; }
  if (is("mode") && n == 2) {
    vaxor::Mode mode;
    if (!strcmp(arg[1], "mit")) mode = vaxor::Mode::Mit;
    else if (!strcmp(arg[1], "pos")) mode = vaxor::Mode::Position;
    else if (!strcmp(arg[1], "speed")) mode = vaxor::Mode::Speed;
    else { reply(false, "ERR mode mit|pos|speed"); return; }
    answer(motor.mode(mode, now), "OK switching; await IDLE", "ERR stop first; need fresh healthy X25 status"); return;
  }
  if (is("arm") && n == 1) {
    answer(motor.arm(now), "OK arming; await ARMED", "ERR need IDLE, selected mode, healthy STOPPED X25"); return;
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
      if (!number(arg[i], values[i - 1])) { reply(false, "ERR expected finite numeric arguments"); return; }
    }
    if (is("mit") && motor.selected() == vaxor::Mode::Mit) {
      ok = motor.targetAtDelta(values[0], t) && duration(values[5], ms);
      t.rpm = values[1]; t.kp = values[2]; t.kd = values[3]; t.current = values[4];
    } else if (is("pos") && motor.selected() == vaxor::Mode::Position) {
      ok = motor.targetAtDelta(values[0], t) && duration(values[2], ms); t.rpm = values[1];
    } else if (is("speed") && motor.selected() == vaxor::Mode::Speed) {
      ok = motor.targetAtDelta(0, t) && duration(values[1], ms); t.rpm = values[0];
    }
  } else { reply(false, "ERR unknown command/argument count; type help"); return; }
  answer(ok && motor.setTarget(t, ms, now), "OK test started; automatic STOP at end",
         "ERR need ARMED, matching mode and values within config limits");
}

bool validRequestId(const char *t) {
  const size_t n = strlen(t);
  if (n < 2 || n > 9 || t[0] != '#') return false;
  for (size_t i = 1; i < n; ++i) if (!isalnum(static_cast<unsigned char>(t[i]))) return false;
  return true;
}
void command(char *line) {
  char *tok[11]{}; size_t total = 0; char *save = nullptr;
  for (char *t = strtok_r(line, " \t\r", &save); t; t = strtok_r(nullptr, " \t\r", &save)) {
    if (total == 11) { requestId = nullptr; logOutput.println("ERR too many arguments"); return; }
    tok[total++] = t;
  }
  if (!total) return;
  requestId = nullptr;
  char **arg = tok; size_t n = total;
  if (tok[0][0] == '#') {
    if (!validRequestId(tok[0])) { logOutput.println("ERR bad request id; use #<1-8 alnum>"); return; }
    requestId = tok[0] + 1; arg = tok + 1; --n;
    if (!n) { reply(false, "ERR empty command"); requestId = nullptr; return; }
  }
  if (n > 10) { reply(false, "ERR too many arguments"); requestId = nullptr; return; }
  dispatch(arg, n);
  requestId = nullptr;
}

// "hb" or "#<id> hb" (before tokenizing, which would modify the line).
bool isHeartbeat(const char *line) {
  if (line[0] == '#') { line = strchr(line, ' '); if (!line) return false; ++line; }
  return strcmp(line, "hb") == 0;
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
        // Heartbeats would flood the log; every other line is echoed for timestamping.
        if (used && !isHeartbeat(line)) logOutput.printf("CMD,%lu,%s\n", static_cast<unsigned long>(millis()), line);
        command(line);
      }
      used = 0; overflow = false;
    } else if (c != '\r' && !overflow) {
      if (used < sizeof(line) - 1) line[used++] = c;
      else { overflow = true; used = 0; }
    }
  }
}

// One configuration for boot and for re-initialisation after a controller reset.
void startCan() {
  const auto settings = makeCanSettings(config::OSCILLATOR_MHZ, config::DIAGNOSTIC_RX);
  ACAN2517FDFilters filters;
  if (config::DIAGNOSTIC_RX) filters.appendPassAllFilter(nullptr);
  else {
    filters.appendFrameFilter(kStandard, vaxor::replyId(config::NODE), nullptr);
    filters.appendFrameFilter(kStandard, vaxor::statusId(config::NODE), nullptr);
  }
  canInitError = can.begin(settings, [] { can.isr(); }, filters);
  canReady = canInitError == 0;
  canEverReady = canEverReady || canReady;
}
// Bench 2026-12-05: mid-run the MCP2518FD dropped to Configuration mode (its reset
// state: TEC=REC=0, TXBO set, no bus errors). It then accepts queued frames without
// ever sending them, so stops "succeed" while the drive keeps the last target. Check
// the operating mode periodically and on every TX rejection; re-initialise if lost.
constexpr uint32_t CAN_CHECK_MS = 50, CAN_RETRY_MS = 200;
void checkCanController(uint32_t now) {
  if (!canEverReady) return; // Boot init failed: wiring problem, see diag.
  if (!canReady) {
    if (now - lastCanCheck < CAN_RETRY_MS) return;
  } else {
    if (!canCheckDue && now - lastCanCheck < CAN_CHECK_MS) return;
    canCheckDue = false;
    lastCanCheck = now;
    const unsigned mode = static_cast<unsigned>(can.currentOperationMode());
    if (mode == static_cast<unsigned>(ACAN2517FDSettings::NormalFD)) return;
    ++canResets;
    logOutput.printf("CAN_RESET,%lu,mode=%u,count=%lu\n", static_cast<unsigned long>(now), mode,
                     static_cast<unsigned long>(canResets));
    if (motor.stage() != vaxor::Stage::Idle) motor.trip("CAN controller reset", now);
  }
  lastCanCheck = now;
  can.end();
  startCan();
  logOutput.printf("CAN_REINIT,%lu,init=0x%08lX,ready=%u\n", static_cast<unsigned long>(millis()),
                   static_cast<unsigned long>(canInitError), canReady);
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0); // No waiting for a host or a full USB TX buffer.
#endif
  delay(300); // Never wait indefinitely for a USB host.
  if (config::STOP_NC_PIN >= 0) pinMode(config::STOP_NC_PIN, INPUT_PULLUP);
  loadParams();
  applyParams();
  SPI.begin(config::SCK, config::MISO, config::MOSI, config::CS);
  const auto settings = makeCanSettings(config::OSCILLATOR_MHZ, config::DIAGNOSTIC_RX);
  startCan();
  logOutput.printf("CAN init=0x%08lX family=%s node=%u OSC=%luMHz arbitration=%lu data=%lu sample=%lu%%/%lu%%\n",
    static_cast<unsigned long>(canInitError), vaxor::familyName(vaxor::FAMILY), config::NODE,
    static_cast<unsigned long>(config::OSCILLATOR_MHZ),
    static_cast<unsigned long>(settings.actualArbitrationBitRate()),
    static_cast<unsigned long>(settings.actualDataBitRate()),
    static_cast<unsigned long>(settings.arbitrationSamplePointFromBitStart()),
    static_cast<unsigned long>(settings.dataSamplePointFromBitStart()));
  help();
  if (config::DIAGNOSTIC_RX) logOutput.println("DIAGNOSTIC: all-ID receive, mode/enable/motion commands disabled");
  logOutput.println("Boot: observing only. Type stop to explicitly request motor stop.");
  logOutput.printf("PARAMS,%s\n", paramSource);
}

void checkStopSwitch() {
  if (config::STOP_NC_PIN >= 0 && digitalRead(config::STOP_NC_PIN) != LOW)
    motor.trip("NC stop switch open", millis());
}
void loop() {
  // Enforce deadlines before queued traffic can refresh the last measurements.
  checkStopSwitch();
  motor.checkSafety(millis());
  checkCanController(millis());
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
  if (activeApp && motor.run() != vaxor::Run::Live) activeApp = nullptr; // stopped/tripped
  updateTraceWindow(millis());
  if (tlmPeriodMs && millis() - lastTlm >= tlmPeriodMs) { lastTlm = millis(); emitTelemetry(lastTlm); }
  static uint32_t lastPrint = 0;
  if (streaming && millis() - lastPrint >= 100) { lastPrint = millis(); printStatus(); }
  logOutput.pump(Serial); // Bounded output only after protection and command handling.
  delay(1);
}
