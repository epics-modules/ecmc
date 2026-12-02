#ifndef ECMC_STREAM_BUFFER_H
#define ECMC_STREAM_BUFFER_H
#include <array>
#include <atomic>
#include <cstdint>

// Single RT producer and single non-RT consumer.
// Configure only when both are stopped. The consumer owns an acquired
// block until release; the producer never waits or overwrites it.
template<unsigned Capacity, unsigned Channels=32, unsigned Slots=3>
class ecmcStreamBuffer {
public:
  static_assert(Capacity && Channels && Slots>=3, "invalid capacity");
  static_assert(ATOMIC_INT_LOCK_FREE==2, "lock-free state required");
  struct Block {
    uint64_t sequence=0, firstCycle=0, dropped=0;
    unsigned samples=0;
    std::array<std::array<double,Capacity>,Channels> data{};
  };
  bool configure(unsigned channels,unsigned samples) noexcept {
    if (!channels || channels>Channels || !samples || samples>Capacity) return false;
    channels_=channels; samples_=samples;
    pos_=write_=read_=0; sequence_=dropped_=0;
    writing_=held_=false;
    for(auto &s:slots_) s.state.store(Free,std::memory_order_relaxed);
    return true;
  }
  // Called at the selected sample cadence. False means the source failed
  // and the caller must terminate the session.
  template<class Reader>
  bool sample(uint64_t cycle,Reader reader) noexcept {
    if (!samples_) return false;
    auto &s=slots_[write_];
    if (!pos_) {
      writing_=s.state.load(std::memory_order_acquire)==Free;
      if (writing_) {
        s.block.firstCycle=cycle;
        s.block.sequence=sequence_;
        s.block.dropped=dropped_;
        s.block.samples=samples_;
      }
    }
    if (writing_) {
      for(unsigned c=0;c<channels_;++c) {
        double value=0;
        if (!reader(c,value)) {
          pos_=0; writing_=false;
          return false;
        }
        s.block.data[c][pos_]=value;
      }
    }
    if (++pos_==samples_) {
      pos_=0; ++sequence_;
      if (writing_) {
        s.state.store(Ready,std::memory_order_release);
        write_=(write_+1)%Slots;
      } else ++dropped_;
      writing_=false;
    }
    return true;
  }
  const Block *acquire() noexcept {
    if (held_) return nullptr;
    auto &s=slots_[read_];
    if (s.state.load(std::memory_order_acquire)!=Ready) return nullptr;
    held_=true;
    return &s.block;
  }
  void release() noexcept {
    if (!held_) return;
    slots_[read_].state.store(Free,std::memory_order_release);
    read_=(read_+1)%Slots; held_=false;
  }
private:
  enum : unsigned {Free,Ready};
  struct Slot { std::atomic<unsigned> state{Free}; Block block{}; };
  std::array<Slot,Slots> slots_{};
  unsigned channels_=0,samples_=0,pos_=0,write_=0,read_=0;
  uint64_t sequence_=0,dropped_=0;
  bool writing_=false,held_=false;
};
#endif
