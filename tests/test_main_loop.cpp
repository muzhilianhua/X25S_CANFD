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
}
