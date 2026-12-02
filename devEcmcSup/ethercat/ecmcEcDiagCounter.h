#ifndef ECMC_EC_DIAG_COUNTER_H
#define ECMC_EC_DIAG_COUNTER_H
#include <atomic>

namespace ecmcEcDiag {
static_assert(ATOMIC_INT_LOCK_FREE==2,"EtherCAT diagnostic counters require lock-free int atomics");
// A cumulative counter can be coalesced without losing the count of failures.
struct Counter {
  std::atomic<int> value{0};
  void store(int count) { value.store(count,std::memory_order_relaxed); }
  int load() const { return value.load(std::memory_order_relaxed); }
};
}
#endif
