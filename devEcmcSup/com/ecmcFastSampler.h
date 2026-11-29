#ifndef ECMC_FAST_SAMPLER_H
#define ECMC_FAST_SAMPLER_H

#include <atomic>
#include <array>
#include <cstdint>
#include <cstddef>
#include <limits>
#include <cmath>

// Finite capture core. One RT producer and one externally serialized
// non-RT controller/reader. No EPICS dependency. Storage must be allocated
// and touched by the owner before entering runtime. The owner must keep
// source descriptors/storage alive until a terminal state is acquired.
// A source reader may only access RT-owned or externally excluded storage.
template <std::size_t Capacity>
class ecmcFastSampler {
public:
  static constexpr unsigned MaxChannels = 32;
  enum State : unsigned { Idle, Armed, Running, Complete, Stopped, Invalid };
  struct Source {
    const void *context = nullptr;
    bool (*read)(const void *, double &) noexcept = nullptr;
  };
  struct Config {
    std::array<Source, MaxChannels> sources{};
    unsigned channels = 0;
    unsigned divisor = 1;
    unsigned samples = 0;
    unsigned timeoutCycles = 0;
  };
  struct Result {
    State state;
    unsigned channels;
    unsigned samples;
    unsigned divisor;
    uint64_t firstCycle;
    unsigned invalidChannel;
  };

  static_assert(Capacity > 0 && Capacity <= std::numeric_limits<unsigned>::max(),
                "Capture capacity must fit in unsigned");
  static_assert(ATOMIC_INT_LOCK_FREE == 2, "Sampler requires lock-free state");

  // Non-RT only, serialized with result reading and release. A terminal
  // capture is immutable until explicitly released by its consumer.
  bool arm(const Config &cfg) noexcept {
    if (state_.load(std::memory_order_acquire) != Idle ||
        !cfg.channels || cfg.channels > MaxChannels ||
        !cfg.divisor || !cfg.samples || cfg.samples > Capacity ||
        !cfg.timeoutCycles ||
        uint64_t(cfg.samples-1)*cfg.divisor >= cfg.timeoutCycles)
      return false;
    for (unsigned i=0; i<cfg.channels; ++i)
      if (!cfg.sources[i].context || !cfg.sources[i].read) return false;
    config_ = cfg;
    count_ = elapsed_ = countdown_ = 0;
    firstCycle_ = 0;
    invalidChannel_ = MaxChannels;
    stop_.store(0,std::memory_order_relaxed);
    state_.store(Armed,std::memory_order_release);
    return true;
  }

  // Non-RT, serialized with arm/release. RT acknowledges at cycle boundary.
  void requestStop() noexcept {
    const auto s = state_.load(std::memory_order_acquire);
    if (s == Armed || s == Running)
      stop_.store(1,std::memory_order_release);
  }

  // RT only. Cycle counter is supplied by the caller; no clock reads.
  void sampleRT(uint64_t cycle) noexcept {
    const auto s = state_.load(std::memory_order_acquire);
    if (s != Armed && s != Running) return;
    if (stop_.load(std::memory_order_acquire)) {
      finishRT(Stopped);
      return;
    }
    if (s == Armed) {
      firstCycle_ = cycle;
      state_.store(Running,std::memory_order_relaxed);
    }
    if (elapsed_++ >= config_.timeoutCycles) {
      finishRT(Stopped);
      return;
    }
    if (countdown_) {
      --countdown_;
      return;
    }
    countdown_ = config_.divisor-1;
    for (unsigned i=0; i<config_.channels; ++i) {
      double value;
      const auto &source = config_.sources[i];
      if (!source.read(source.context,value) || !std::isfinite(value)) {
        invalidChannel_ = i;
        finishRT(Invalid);
        return;
      }
      data_[i][count_] = value;
    }
    if (++count_ == config_.samples) finishRT(Complete);
  }

  // Called by the RT producer when leaving runtime, before source teardown.
  // No caller may race arm() with runtime exit; enforce that at integration.
  void runtimeExitRT() noexcept {
    const auto s = state_.load(std::memory_order_acquire);
    if (s == Armed || s == Running) finishRT(Stopped);
  }

  State state() const noexcept {
    return static_cast<State>(state_.load(std::memory_order_acquire));
  }

  // Non-RT only: pointer stays valid until release; no partial row exposed.
  bool result(Result &out) const noexcept {
    const auto s = state();
    if (s != Complete && s != Stopped && s != Invalid) return false;
    out = {s,config_.channels,count_,config_.divisor,firstCycle_,invalidChannel_};
    return true;
  }
  const double *channel(unsigned i) const noexcept {
    Result r{};
    return result(r) && i<r.channels ? data_[i].data() : nullptr;
  }
  bool release() noexcept {
    Result r{};
    if (!result(r)) return false;
    config_ = Config{};
    state_.store(Idle,std::memory_order_release);
    return true;
  }

private:
  void finishRT(State s) noexcept {
    state_.store(s,std::memory_order_release);
    // Do not touch capture fields after publishing terminal state.
  }
  std::atomic<unsigned> state_{Idle};
  std::atomic<unsigned> stop_{0};
  Config config_{};
  unsigned count_=0, elapsed_=0, countdown_=0;
  uint64_t firstCycle_=0;
  unsigned invalidChannel_=MaxChannels;
  std::array<std::array<double,Capacity>,MaxChannels> data_{};
};

#endif
