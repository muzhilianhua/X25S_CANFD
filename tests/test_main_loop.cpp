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
  if(status) { m.data[16]=state; m.data[19]=2; }
  return m;
}
void reset() {
  motor.~Controller(); new (&motor) vaxor::Controller(config::NODE,transport,makeLimits());
  can.received.clear(); can.sent.clear(); can.accept=true;
  logOutput=NonBlockingLog<>(); streaming=false; reportedStage=vaxor::Stage::Idle;
  Serial.input.clear(); Serial.output.clear(); Serial.freeBytes=0; Serial.writeCalls=0;
  testMillis=1000; testStopLevel=LOW;
}
void armThroughLoop() {
  can.received.push_back(sample(true,3,millis())); loop();
  Serial.send("arm\n"); loop(); assert(motor.stage()==vaxor::Stage::WaitStop);
  can.received.push_back(sample(true,3,millis())); loop(); assert(motor.stage()==vaxor::Stage::WaitSeed);
  can.received.push_back(sample(false,3,millis())); loop(); assert(motor.stage()==vaxor::Stage::WaitRun);
  can.received.push_back(sample(true,4,millis())); loop(); assert(motor.stage()==vaxor::Stage::Armed);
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
  assert(can.sent.back().frame.len==8 && can.sent.back().frame.data[0]==0);
  can.received.push_back(sample(true,3,stopAt-1)); loop();
  assert(motor.stage()==vaxor::Stage::Stopping); // Pre-request queue entry cannot confirm stop.
  can.received.push_back(sample(true,3,millis())); loop();
  assert(motor.stage()==vaxor::Stage::Idle);

  reset(); armThroughLoop(); const uint32_t oldRx=millis()-1;
  testMillis+=180; can.received.push_back(sample(true,4,oldRx));
  const size_t before=can.sent.size(); loop();
  assert(motor.stage()==vaxor::Stage::Stopping && !motor.fresh(millis()));
  for(size_t i=before;i<can.sent.size();++i) assert(can.sent[i].frame.len==8 && can.sent[i].frame.data[0]==0);

  reset(); armThroughLoop();
  testMillis+=5; // A target would be due, but queued stop must win.
  const size_t beforeBang=can.sent.size();
  Serial.send("!"); loop();
  assert(motor.stage()==vaxor::Stage::Stopping);
  for(size_t i=beforeBang;i<can.sent.size();++i)
    assert(can.sent[i].frame.len==8 && can.sent[i].frame.data[0]==0);
  Serial.freeBytes=64; const size_t pending=logOutput.pending(); loop();
  assert(Serial.writeCalls==1 && pending-logOutput.pending()<=64);
  std::puts("PASS main loop: actual command/RX/safety/log wiring, congested host, 100ms deadline, stop/!, old stop rejection and stale RX timeout");
  traceTests();
}
