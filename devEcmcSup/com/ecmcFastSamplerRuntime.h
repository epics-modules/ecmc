#ifndef ECMC_FAST_SAMPLER_RUNTIME_H
#define ECMC_FAST_SAMPLER_RUNTIME_H

#include "ecmcFastSamplerBinding.h"

// Runtime gate for the independent sampler. All non-RT calls are serialized
// by the owner. Only the cyclic thread calls tick/exit. Closing does not
// wait for the cyclic thread: it first closes admission, then waits for
// an in-flight sample (if any) outside RT. No additional RT locks.
template <std::size_t Capacity>
class ecmcFastSamplerRuntime {
public:
  using Sampler = ecmcFastSamplerBinding<Capacity>;
  using Core = typename Sampler::Core;
  enum Gate : unsigned { Closed, Ready, Enabled, Sampling, Closing };
  static_assert(ATOMIC_INT_LOCK_FREE == 2,"lock-free gate required");

  // Non-RT, only after runtime has started.
  bool open() noexcept {
    unsigned expected=Closed;
    return gate_.compare_exchange_strong(expected,Ready,std::memory_order_acq_rel);
  }
  bool arm(const typename Sampler::Bindings &bindings,unsigned channels,
           unsigned divisor,unsigned samples,unsigned timeoutCycles) {
    if (gate_.load(std::memory_order_acquire)!=Ready) return false;
    if (!sampler_.arm(bindings,channels,divisor,samples,timeoutCycles)) return false;
    unsigned expected=Ready;
    if (gate_.compare_exchange_strong(expected,Enabled,std::memory_order_release,
                                      std::memory_order_relaxed)) return true;
    // RT exit may close the gate while arm is preparing. No producer can
    // access a configuration that was never published as Enabled.
    sampler_.runtimeExitRT();
    return false;
  }
  bool armStream(const typename Sampler::Bindings &bindings,unsigned channels,
                 unsigned divisor,unsigned samples) {
    if (gate_.load(std::memory_order_acquire)!=Ready) return false;
    if (!sampler_.armStream(bindings,channels,divisor,samples)) return false;
    unsigned expected=Ready;
    if (gate_.compare_exchange_strong(expected,Enabled,std::memory_order_release,
                                      std::memory_order_relaxed)) return true;
    sampler_.runtimeExitRT();
    return false;
  }
  const typename Sampler::Stream::Block *acquireBlock() noexcept {
    return sampler_.acquireBlock();
  }
  void releaseBlock() noexcept { sampler_.releaseBlock(); }
  void tick(uint64_t cycle) noexcept {
    if (gate_.load(std::memory_order_relaxed)!=Enabled) return;
    unsigned expected=Enabled;
    if (!gate_.compare_exchange_strong(expected,Sampling,std::memory_order_acquire,
                                      std::memory_order_relaxed)) return;
    sampler_.sampleRT(cycle);
    const auto s=sampler_.state();
    expected=Sampling;
    if (!gate_.compare_exchange_strong(expected,
          s==Core::Armed || s==Core::Running ? Enabled : Ready,
          std::memory_order_release,std::memory_order_relaxed)) {
      // Non-RT closed admission while a sample was in flight.
      sampler_.runtimeExitRT();
      gate_.store(Closed,std::memory_order_release);
    }
  }
  // Non-RT under owner serialization. Returns false only when the cyclic
  // thread owns an in-flight sample; caller must wait for closed() before
  // destroying/reconfiguring sources. Never wait while holding an RT lock.
  bool close() noexcept {
    const auto old=gate_.exchange(Closing,std::memory_order_acq_rel);
    if (old==Sampling || old==Closing) return false;
    sampler_.runtimeExitRT(); // exclusive producer access after closing gate
    gate_.store(Closed,std::memory_order_release);
    return true;
  }
  // RT thread exit; never called concurrently with tick().
  void exit() noexcept {
    // If close() owns Closing, do not touch the sampler.
    unsigned expected=gate_.load(std::memory_order_acquire);
    while (expected==Enabled || expected==Ready) {
      if (gate_.compare_exchange_strong(expected,Closing,std::memory_order_acq_rel)) {
        // Ready may include an unpublished non-RT arm; don't touch its data.
        if (expected==Enabled) sampler_.runtimeExitRT();
        gate_.store(Closed,std::memory_order_release);
        return;
      }
    }
  }
  bool closed() const noexcept { return gate_.load(std::memory_order_acquire)==Closed; }
  void requestStop() noexcept { sampler_.requestStop(); }
  typename Core::State state() const noexcept { return sampler_.state(); }
  bool result(typename Core::Result &r) const noexcept { return sampler_.result(r); }
  const double *channel(unsigned i) const noexcept { return sampler_.channel(i); }
  bool release() noexcept {
    const auto g=gate_.load(std::memory_order_acquire);
    return (g==Ready || g==Closed) && sampler_.release();
  }
private:
  std::atomic<unsigned> gate_{Closed};
  Sampler sampler_{};
};
#endif
