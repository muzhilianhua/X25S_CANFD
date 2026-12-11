#include "../src/main.cpp"
#include <cassert>
#include <cstdio>
#include <new>

CANFDMessage sample(bool status, uint8_t state, uint32_t at) {
  CANFDMessage m;
  m.id=status ? vaxor::statusId(config::NODE) : vaxor::replyId(config::NODE);
  m.len=status ? 20 : 12; m.rxTimestampValid=true; m.rxMillis=at;
  vaxor::put16(m.data,vaxor::commandId(config::NODE));
  vaxor::put32(m.data+2,0x80000000);
  vaxor::put16(m.data+6,0x8000); vaxor::put16(m.data+8,0x8000);
  if(status) { m.data[16]=state; m.data[19]=vaxor::expectedMotorType(); }
  return m;
}
void reset() {
  motor.~Controller(); new (&motor) vaxor::Controller(config::NODE,transport,makeLimits());
  can.received.clear(); can.sent.clear(); can.accept=true;
  can.mode=0; can.beginError=0; canReady=canEverReady=true; canCheckDue=false;
  canResets=0; lastCanCheck=0; canInitError=0;
  logOutput=NonBlockingLog<>(); streaming=false; reportedStage=vaxor::Stage::Idle;
  Serial.input.clear(); Serial.output.clear(); Serial.freeBytes=0; Serial.writeCalls=0;
  testMillis=1000; testStopLevel=LOW;
  paramSet.resetDefaults(); paramSource="defaults"; activeApp=nullptr; requestId=nullptr;
  tlmPeriodMs=0; lastTlm=0; tlmSeq=0; tlmDropped=0; tracing=false; traceOpen=false;
  testNvs().clear(); testNvsFailWrites=false;
}
void armThroughLoop() {
  can.received.push_back(sample(true,3,millis())); loop();
  Serial.send("arm\n"); loop(); assert(motor.stage()==vaxor::Stage::WaitStop);
  can.received.push_back(sample(true,3,millis())); loop(); assert(motor.stage()==vaxor::Stage::WaitSeed);
  can.received.push_back(sample(false,3,millis())); loop(); assert(motor.stage()==vaxor::Stage::WaitRun);
  can.received.push_back(sample(true,4,millis())); loop(); assert(motor.stage()==vaxor::Stage::Armed);
}
bool isStop(const CANFDMessage &f) { return f.len==8 && f.data[0]==0; }
// Zero speed, kp=kd=0, zero current: the fallback target sent after every stop.
bool isNeutral(const CANFDMessage &f) {
  return f.len==12 && vaxor::get16(f.data+4)==0x8000 && vaxor::get16(f.data+6)==0 &&
         vaxor::get16(f.data+8)==0 && vaxor::get16(f.data+10)==0x8000;
}
size_t count(const std::string &s, const char *needle) {
  size_t n = 0;
  for (size_t at = s.find(needle); at != std::string::npos; at = s.find(needle, at + 1)) ++n;
  return n;
}
// Everything written since the previous drain, including bytes loop() already pumped.
std::string drain() {
  Serial.freeBytes = 1 << 20;
  while (logOutput.pending()) logOutput.pump(Serial, 1 << 20);
  std::string out; out.swap(Serial.output);
  return out;
}
void traceTests() {
  // Disabled by default: a test produces no per-frame lines.
  reset(); tracing = false; traceOpen = false; armThroughLoop();
  Serial.send("mit 1 0 0.008 1 0 100\n"); loop();
  for (unsigned i = 0; i < 10; ++i) { can.received.push_back(sample(false, 4, millis())); loop(); }
  assert(count(drain(), "\nT,") == 0);

  reset(); tracing = false; traceOpen = false;
  Serial.send("trace on\n"); loop(); assert(tracing && !traceOpen); // Armed, but no window before a test.
  armThroughLoop(); drain();
  for (unsigned i = 0; i < 5; ++i) { can.received.push_back(sample(false, 4, millis())); loop(); }
  assert(count(drain(), "T,") == 0); // ARMED without a target is not traced.

  Serial.send("mit 1 0 0.008 1 0 100\n"); loop(); assert(traceOpen);
  unsigned frames = 0;
  while (motor.testing()) {
    can.received.push_back(sample(false, 4, millis())); ++frames;
    if (frames % 4 == 0) { can.received.push_back(sample(true, 4, millis())); ++frames; }
    loop();
  }
  assert(motor.stage() == vaxor::Stage::Stopping && traceOpen);
  can.received.push_back(sample(true, 3, millis())); ++frames; loop();
  assert(motor.stage() == vaxor::Stage::Idle && traceOpen); // Tail keeps recording spring-back.
  const uint32_t idleAt = millis();
  while (millis() - idleAt < TRACE_TAIL_MS - 5) {
    if ((millis() - idleAt) % 20 == 0) { can.received.push_back(sample(true, 3, millis())); ++frames; }
    loop();
  }
  assert(traceOpen);
  while (traceOpen) loop();
  const std::string out = drain();
  assert(count(out, "TRACE_BEGIN,") == 1 && count(out, "TRACE_END,") == 1);
  assert(count(out, "\nT,") == frames && count(out, ",s,") > 0 && count(out, ",r,") > 0);
  char expected[64];
  std::snprintf(expected, sizeof(expected), "lines=%u,trace_drop=0,log_drop=0", frames);
  assert(out.find(expected) != std::string::npos);
  assert(out.find("T,") > out.find("TRACE_BEGIN") && out.rfind("T,") < out.find("TRACE_END"));

  // trace off closes an open window immediately; overflow is reported, never blocks,
  // and the headroom keeps TRACE_END itself from being dropped.
  reset(); tracing = true; traceOpen = false; armThroughLoop(); drain(); Serial.freeBytes = 0;
  Serial.send("mit 1 0 0.008 1 0 3000\n"); loop(); assert(traceOpen);
  for (unsigned i = 0; i < 400; ++i) {
    can.received.push_back(sample(false, 4, millis()));
    if (i % 20 == 0) can.received.push_back(sample(true, 4, millis()));
    loop();
  }
  assert(motor.testing()); // Host not reading: control continues, log drops are counted.
  Serial.send("trace off\n"); loop(); assert(!traceOpen && motor.testing());
  const std::string offOut = drain();
  assert(count(offOut, "TRACE_END,") == 1 && offOut.find("trace_drop=0,") == std::string::npos);
  std::puts("PASS trace: off by default, test-only window, every accepted frame, 500 ms tail, close on off, overflow counted");
}
// Advance `ms` loops feeding fresh reply/status frames; optional host heartbeat.
void runFed(unsigned ms, bool hb, uint8_t state = 4) {
  for (unsigned i = 0; i < ms; ++i) {
    can.received.push_back(sample(false, state, millis()));
    if (millis() % 20 == 0) can.received.push_back(sample(true, state, millis()));
    if (hb && i % 100 == 0) Serial.send("hb\n");
    loop();
  }
}
void hostLinkTests() {
  reset(); drain();
  Serial.send("#a1 info\n"); loop();
  std::string out = drain();
  assert(count(out, "INFO,fw=x25s-host-v1") == 1 && count(out, "ACK,a1,OK,OK") == 1);
  Serial.send("#p1 param list\n"); loop(); out = drain();
  assert(count(out, "\nPARAM,") == params::COUNT || count(out, "PARAM,") == params::COUNT + 0);
  assert(count(out, "PARAM_END,") == 1 && count(out, "ACK,p1,OK") == 1);
  Serial.send("#p2 param set lim.cmd_rpm 99999\n"); loop(); out = drain();
  assert(count(out, "ACK,p2,ERR,ERR out of range") == 1);
  Serial.send("#p3 param set lim.fb_rpm 100\n"); loop(); out = drain(); // below cmd_rpm: cross rule
  assert(count(out, "ACK,p3,ERR,ERR lim.fb_rpm must exceed lim.cmd_rpm") == 1);
  Serial.send("#p4 param set lim.cmd_rpm 500\n"); loop(); out = drain();
  assert(count(out, "ACK,p4,OK") == 1 && motor.limits().commandRpm == 500);
  Serial.send("#p5 param save\n"); loop(); out = drain();
  assert(count(out, "ACK,p5,OK,OK saved to NVS") == 1 && testNvs().size() == 1);
  // Reboot with the saved set, then with a corrupted one.
  paramSet.resetDefaults(); loadParams(); assert(paramSet.get(params::LIM_CMD_RPM) == 500 && !strcmp(paramSource, "nvs"));
  testNvs().begin()->second[20] ^= 0xFF;
  paramSet.resetDefaults(); loadParams(); out = drain();
  assert(paramSet.get(params::LIM_CMD_RPM) == config::MAX_COMMAND_RPM && count(out, "PARAM_ERR,blob crc") == 1);
  testNvsFailWrites = true; Serial.send("#p6 param save\n"); loop(); out = drain();
  assert(count(out, "ACK,p6,ERR,ERR NVS write failed") == 1);
  Serial.send("#!x info\n"); loop(); // '!' is the emergency stop byte, never part of an id
  Serial.send("#toolongid9 info\n"); loop(); out = drain();
  assert(count(out, "ERR bad request id") == 1);

  // Heartbeats are not echoed; telemetry flows and is dropped (counted) when the host stalls.
  reset(); armThroughLoop(); drain();
  Serial.send("#t1 tlm 100\n"); loop();
  runFed(300, true); out = drain();
  assert(count(out, "ACK,t1,OK") == 1 && count(out, "CMD,") == 1 && count(out, "TLM,") >= 25);
  Serial.send("#l1 param set lim.cmd_rpm 400\n"); loop(); out = drain();
  assert(count(out, "ACK,l1,ERR,ERR parameters are locked while the motor is active") == 1);

  // App lifecycle: start needs ARMED+MIT, runs on heartbeats, trips without them.
  Serial.send("#s1 app servo start\n"); loop(); out = drain();
  assert(count(out, "ACK,s1,OK") == 1 && activeApp == &servoApp && motor.run() == vaxor::Run::Live);
  Serial.send("#s2 app set goal 0.01\n"); loop(); out = drain(); // fake rotor never moves
  assert(count(out, "ACK,s2,OK,OK setpoint updated") == 1);
  Serial.send("#s3 app set tau 1\n"); loop(); out = drain();
  assert(count(out, "ACK,s3,ERR,ERR unknown key for this app") == 1);
  Serial.send("#s4 app torque start\n"); loop(); out = drain();
  assert(count(out, "ACK,s4,ERR,ERR an app is already running") == 1);
  runFed(400, true); assert(motor.run() == vaxor::Run::Live);
  runFed(700, false);
  assert(motor.stage() != vaxor::Stage::Armed && activeApp == nullptr);
  assert(!strcmp(motor.reason(), "host heartbeat lost"));

  reset(); drain(); Serial.send("#s5 app admit start\n"); loop(); out = drain();
  assert(count(out, "ACK,s5,ERR,ERR need ARMED in MIT mode") == 1);
  std::puts("PASS host link: ACK ids, info, param list/get/set/cross-rule/lock/save/NVS reload/corruption, tlm + no hb echo, app start/set/heartbeat trip");
}
// Bench 2026-12-05: MCP2518FD fell back to Configuration mode mid-run (TEC=REC=0,
// TXBO set); queued stops never left the chip and the drive kept the last torque.
void canWatchdogTests() {
  // Live torque-style run; the controller resets, the next target is rejected.
  reset(); armThroughLoop(); drain();
  Serial.send("mit 1 0 0.008 1 0 1000\n"); loop(); assert(motor.testing());
  can.mode=4; can.accept=false; testMillis+=10; loop();
  assert(motor.stage()==vaxor::Stage::Stopping && !strcmp(motor.cause(),"target TX rejected"));
  assert(can.begins==1); // Detected on the next pass, not in the same tick.
  loop();
  assert(can.ends==1 && can.begins==2 && can.mode==0 && canReady && canResets==1);
  std::string out=drain();
  assert(count(out,"CAN_RESET,")==1 && out.find("mode=4,count=1")!=std::string::npos);
  assert(count(out,"CAN_REINIT,")==1 && out.find("init=0x00000000,ready=1")!=std::string::npos);
  // Re-initialised chip sends again: stops + neutral targets reach the drive ...
  can.accept=true; can.sent.clear();
  for(unsigned i=0;i<100;++i) loop();
  size_t stops=0, neutral=0;
  for(const auto &sent:can.sent) { stops+=isStop(sent.frame); neutral+=isNeutral(sent.frame); }
  assert(stops>=4 && neutral>=4 && stops+neutral==can.sent.size());
  // ... and a newer stopped status confirms the stop.
  can.received.push_back(sample(true,3,millis())); loop();
  assert(motor.stage()==vaxor::Stage::Fault && motor.stopConfirmed());
  Serial.send("status\n"); loop(); out=drain();
  assert(out.find("cause=target TX rejected,stop_ok=1,can_reset=1")!=std::string::npos);
  assert(out.find("reason=target TX rejected,")!=std::string::npos);

  // Still unconfirmed past the window: FAULT keeps sending instead of going silent.
  reset(); armThroughLoop(); drain();
  Serial.send("stop\n"); loop();
  for(unsigned i=0;i<700;++i) loop();
  assert(motor.stage()==vaxor::Stage::Fault && !motor.stopConfirmed());
  can.sent.clear(); for(unsigned i=0;i<200;++i) loop();
  stops=0; for(const auto &sent:can.sent) stops+=isStop(sent.frame);
  assert(stops>=9);
  Serial.send("status\n"); loop(); out=drain();
  assert(out.find("reason=STOP UNCONFIRMED (stop request): remove motor power")!=std::string::npos);
  assert(out.find("stop_ok=0")!=std::string::npos);

  // Idle: the periodic check re-initialises without commanding the motor.
  reset(); can.received.push_back(sample(true,3,millis())); loop(); drain();
  can.mode=4; can.sent.clear();
  for(unsigned i=0;i<60;++i) loop();
  assert(canResets==1 && can.mode==0 && motor.stage()==vaxor::Stage::Idle && can.sent.empty());

  // Re-init failure: CAN stays down (nothing sent), retried every 200 ms until it works.
  reset(); can.mode=4; can.beginError=0x1000; loop();
  assert(!canReady && can.begins>=1);
  const unsigned failedBegins=can.begins;
  for(unsigned i=0;i<150;++i) loop();
  assert(can.begins==failedBegins); // No retry storm inside 200 ms.
  can.beginError=0; for(unsigned i=0;i<60;++i) loop();
  assert(canReady && can.mode==0 && canResets==1);
  std::puts("PASS CAN watchdog: config-mode reset detected on TX reject and periodically, re-init, stop fallback confirmed, cause/stop_ok/can_reset reported, bounded retries");
}
int main() {
  setup(); assert(Serial.timeout==0 && canReady);
  reset(); armThroughLoop();
  Serial.send("stream on\nmit 1 0 0.008 1 0 100\n");
  const uint32_t targetAt=millis(); loop(); assert(motor.testing());
  // Host has stopped reading, while commands and feedback continue arriving.
  for (unsigned i=0;i<120;++i) {
    if(i%20==0) can.received.push_back(sample(true,4,millis()));
    Serial.send("help\n");
    loop();
  }
  assert(motor.stage()==vaxor::Stage::Stopping && !motor.testing());
  bool stoppedOnTime=false;
  for(const auto &sent:can.sent)
    if(sent.frame.len==8 && sent.frame.data[0]==0 && sent.at==targetAt+100) stoppedOnTime=true;
  assert(stoppedOnTime && Serial.writeCalls==0 && logOutput.dropped()>0);
  assert(millis()==targetAt+121); // No serial congestion advanced the fake clock.

  reset(); armThroughLoop(); Serial.send("stop\n");
  const uint32_t stopAt=millis(); loop();
  assert(motor.stage()==vaxor::Stage::Stopping && can.sent.back().at==stopAt);
  assert(isStop(can.sent[can.sent.size()-2].frame) && isNeutral(can.sent.back().frame));
  can.received.push_back(sample(true,3,stopAt-1)); loop();
  assert(motor.stage()==vaxor::Stage::Stopping); // Pre-request queue entry cannot confirm stop.
  can.received.push_back(sample(true,3,millis())); loop();
  assert(motor.stage()==vaxor::Stage::Idle);

  reset(); armThroughLoop(); const uint32_t oldRx=millis()-1;
  testMillis+=180; can.received.push_back(sample(true,4,oldRx));
  const size_t before=can.sent.size(); loop();
  assert(motor.stage()==vaxor::Stage::Stopping && !motor.fresh(millis()));
  for(size_t i=before;i<can.sent.size();++i) assert(isStop(can.sent[i].frame) || isNeutral(can.sent[i].frame));

  reset(); armThroughLoop();
  testMillis+=5; // A target would be due, but queued stop must win.
  const size_t beforeBang=can.sent.size();
  Serial.send("!"); loop();
  assert(motor.stage()==vaxor::Stage::Stopping);
  for(size_t i=beforeBang;i<can.sent.size();++i)
    assert(isStop(can.sent[i].frame) || isNeutral(can.sent[i].frame));
  Serial.freeBytes=64; const size_t pending=logOutput.pending(); loop();
  assert(Serial.writeCalls==1 && pending-logOutput.pending()<=64);
  std::puts("PASS main loop: actual command/RX/safety/log wiring, congested host, 100ms deadline, stop/!, old stop rejection and stale RX timeout");
  traceTests();
  hostLinkTests();
  canWatchdogTests();
}
