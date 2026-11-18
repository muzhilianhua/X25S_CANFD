#include <ACAN2517FD_RxTiming.h>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
static void word(uint8_t *p, uint32_t value) {
  for (unsigned i=0;i<4;++i) p[i]=uint8_t(value>>(8*i));
}
int main() {
  using namespace acan2517fd;
  assert(timestampControl(20000000)==0x10013 && timestampControl(40000000)==0x10027);
  assert(receiveMillis(200,200000,20000)==20); // Hardware backlog, not drain time.
  assert(receiveMillis(200,200001,20000)==19); // Conservative sub-ms rounding.
  assert(receiveMillis(15,0x50,0xFFFFFFF0)==14); // TBC wrap.
  assert(receiveMillis(0,2000,0)==0xFFFFFFFEU); // Host millis wrap.
  for (bool timestamps : {false,true}) {
    for (unsigned dlc : {8U,9U,11U,15U}) {
      const unsigned len = dlc==8 ? 8 : dlc==9 ? 12 : dlc==11 ? 20 : 64;
      uint8_t raw[76]{};
      word(raw,0x706); word(raw+4,dlc | 0xC0 | (3U<<11));
      const unsigned header=timestamps ? 12 : 8;
      if (timestamps) word(raw+8,20000);
      for (unsigned i=0;i<len;++i) raw[header+i]=uint8_t(i^0xA5);
      CANFDMessage m;
      assert(decodeRxObject(raw,header+len,timestamps,200,200000,m));
      assert(m.id==0x706 && !m.ext && m.idx==3 && m.len==len && m.type==CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH);
      for (unsigned i=0;i<len;++i) assert(m.data[i]==uint8_t(i^0xA5));
      assert(m.rxTimestampValid==timestamps && (!timestamps || m.rxMillis==20));
      assert(!decodeRxObject(raw,header+len-1,timestamps,200,200000,m));
    }
  }
  uint8_t raw[20]{}; CANFDMessage m;
  const uint32_t ext=0x1234567;
  word(raw,((ext>>18)&0x7FF) | ((ext&0x3FFFF)<<11)); word(raw+4,0x10|0x80|8);
  assert(decodeRxObject(raw,16,false,0,0,m) && m.ext && m.id==ext && m.type==CANFDMessage::CANFD_NO_BIT_RATE_SWITCH);
  word(raw+4,0x20|8); assert(decodeRxObject(raw,16,false,0,0,m) && m.type==CANFDMessage::CAN_REMOTE);
  word(raw+4,8); assert(decodeRxObject(raw,16,false,0,0,m) && m.type==CANFDMessage::CAN_DATA);
  assert(!decodeRxObject(raw,7,false,0,0,m) && !decodeRxObject(raw,11,true,0,0,m));
  std::puts("PASS RX hardware timing: TSCON, hardware backlog, both clock rollovers, 8/12/20/64-byte objects, legacy/extended/RTR/FD formats, bounds");
}
