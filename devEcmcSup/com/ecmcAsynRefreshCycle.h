#ifndef ECMC_ASYN_REFRESH_CYCLE_H
#define ECMC_ASYN_REFRESH_CYCLE_H
#include <atomic>
#include <cstdint>

namespace ecmcAsynRefreshCycle {
// Direct lookup for normal sampling intervals. Arbitrarily long intervals
// retain the original fixed-phase TLS fallback, without a sampling limit.
// Registration is startup-only, serialized by the existing main-port lock.
constexpr unsigned maxTablePeriod=4096;
static_assert(ATOMIC_INT_LOCK_FREE==2,"Phase table requires lock-free unsigned atomics");
struct PhaseTable {
  std::atomic<unsigned> phase[maxTablePeriod+1]{};
  unsigned periods[maxTablePeriod]{};
  std::atomic<unsigned> count{0};

  void registerPeriod(unsigned period) {
    if (period<=1 || period>maxTablePeriod) return;
    const unsigned n=count.load(std::memory_order_relaxed);
    for (unsigned i=0;i<n;++i)
      if (periods[i]==period) return;
    periods[n]=period;
    count.store(n+1,std::memory_order_release);
  }
  void update(uint64_t cycle) {
    const unsigned n=count.load(std::memory_order_acquire);
    for (unsigned i=0;i<n;++i) {
      const unsigned period=periods[i];
      phase[period].store(static_cast<unsigned>(cycle%period),std::memory_order_relaxed);
    }
  }
};
inline PhaseTable table;
struct Reference {
  uint64_t cycle=0;
  unsigned cachedPeriod=0, cachedPhase=0;
  bool active=false;
  void begin(uint64_t value) {
    cycle=value;
    cachedPeriod=0;
    active=true;
    table.update(value);
  }
  bool due(unsigned period,unsigned phase) {
    if (!active || period<=1 || phase>=period) return false;
    if (cachedPeriod!=period) {
      cachedPhase=static_cast<unsigned>(cycle%period);
      cachedPeriod=period;
    }
    return cachedPhase==phase;
  }
};
inline Reference& reference() {
  static thread_local Reference value;
  return value;
}
// Negative values encode a fixed phase in the existing signed counter.
inline int encode(unsigned phase) { return -static_cast<int>(phase)-1; }
inline unsigned decode(int counter) { return static_cast<unsigned>(-(counter+1)); }
inline bool due(int period,int counter) {
  if (period<=1 || counter>=0) return false;
  const unsigned phase=decode(counter);
  if (static_cast<unsigned>(period)<=maxTablePeriod) {
    // Fast reject: one indexed relaxed load, no TLS access or modulo.
    if (table.phase[period].load(std::memory_order_relaxed)!=phase) return false;
    // Only the cyclic producer may perform a scheduled publication.
    return reference().active;
  }
  return reference().due(static_cast<unsigned>(period),phase);
}
}
#endif
