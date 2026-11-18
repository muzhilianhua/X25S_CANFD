#include "nonblocking_log.h"
#include <cassert>
#include <cstdio>
#include <string>
struct Sink {
  int available=0;
  size_t calls=0, maxWrite=1000;
  std::string output;
  int availableForWrite() const { return available; }
  size_t write(const uint8_t *p, size_t n) {
    assert(available>0 && n<=size_t(available) && n<=64);
    ++calls;
    const size_t written=std::min(n,maxWrite);
    output.append(reinterpret_cast<const char *>(p),written);
    available-=int(written); return written;
  }
};
int main() {
  NonBlockingLog<16> log; Sink sink;
  assert(log.println("1234567") && log.println("abcdefg") && log.pending()==16);
  assert(!log.println("dropped") && log.dropped()==1 && log.pending()==16);
  for (unsigned i=0;i<1000;++i) assert(log.pump(sink)==0);
  assert(sink.calls==0); // A full/disconnected sink never receives a write.
  sink.available=5; sink.maxWrite=2;
  assert(log.pump(sink)==2 && log.pending()==14);
  sink.available=64; sink.maxWrite=64;
  while(log.pending()) log.pump(sink);
  assert(sink.output=="1234567\nabcdefg\n");
  assert(log.printf("%s-%d","wrap",123));
  sink.available=64; while(log.pending()) log.pump(sink);
  assert(sink.output=="1234567\nabcdefg\nwrap-123");
  const std::string huge(2048,'x');
  assert(!log.printf("%s",huge.c_str()) && log.dropped()==2 && log.pending()==0);
  NonBlockingLog<256> bounded;
  assert(bounded.printf("%s",std::string(200,'q').c_str()));
  sink.available=256; assert(bounded.pump(sink)==64 && bounded.pending()==136);
  assert(bounded.pump(sink,0)==0);
  std::puts("PASS nonblocking log: full/disconnected sink, overflow, wrap, partial writes, format bounds, 64-byte pump budget");
}
