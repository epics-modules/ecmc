#ifndef ECMC_ASYN_REFRESH_CYCLE_H
#define ECMC_ASYN_REFRESH_CYCLE_H
#include <cstdint>

namespace ecmcAsynRefreshCycle {
// Only the cyclic producer establishes a cycle reference. No cross-thread
// reads, atomics, locks, allocations or clock measurements are needed.
struct Reference {
  uint64_t cycle=0;
  unsigned cachedPeriod=0, cachedPhase=0;
  bool active=false;
  void begin(uint64_t value) {
    cycle=value;
    cachedPeriod=0;
    active=true;
  }
  bool due(unsigned period,unsigned phase) {
    if (!active || period<=1 || phase>=period) return false;
    // Reuse the modulo for consecutive parameters with the same period.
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
// Valid periods are positive int32_t values; -(phase+1) is representable.
inline int encode(unsigned phase) { return -static_cast<int>(phase)-1; }
inline unsigned decode(int counter) { return static_cast<unsigned>(-(counter+1)); }
inline bool due(int period,int counter) {
  return period>1 && counter<0 &&
         reference().due(static_cast<unsigned>(period),decode(counter));
}
}
#endif
