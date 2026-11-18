#include <ACAN2517FD_ACANFDBuffer.h>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <thread>
int main() {
  ACANFDBuffer empty; empty.initWithSize(0);
  CANFDMessage m;
  assert(!empty.append(m) && !empty.remove(m));
  for (uint32_t capacity : {1U, 32U}) {
    ACANFDBuffer queue; queue.initWithSize(capacity);
    constexpr uint32_t total = 200000;
    std::atomic<bool> start{false}, done{false};
    std::thread producer([&] {
      while (!start.load()) std::this_thread::yield();
      for (uint32_t i=1; i<=total; ++i) {
        CANFDMessage value; value.id=i; value.len=8;
        value.data32[0]=i; value.data32[1]=~i;
        value.rxMillis=i*5; value.rxTimestampValid=true;
        while (!queue.append(value)) std::this_thread::yield();
      }
    });
    std::thread consumer([&] {
      while (!start.load()) std::this_thread::yield();
      for (uint32_t expected=1; expected<=total; ++expected) {
        CANFDMessage value;
        while (!queue.remove(value)) std::this_thread::yield();
        assert(value.id==expected && value.data32[0]==expected && value.data32[1]==~expected);
        assert(value.rxTimestampValid && value.rxMillis==expected*5);
      }
      done.store(true);
    });
    start.store(true);
    while (!done.load()) {
      assert(queue.count()<=capacity && queue.size()==capacity);
      (void)queue.isFull(); (void)queue.peakCount();
      std::this_thread::yield();
    }
    producer.join(); consumer.join();
    assert(queue.count()==0 && !queue.remove(m));
    queue.initWithSize(2); assert(queue.size()==2 && queue.peakCount()==0);
    assert(queue.append(m) && queue.append(m) && !queue.append(m));
    assert(queue.isFull() && queue.peakCount()==3);
    std::printf("PASS RX queue: capacity=%u, %u concurrent ordered frames, metadata and wrap/full/empty/reset\n", capacity,total);
  }
}
