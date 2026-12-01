#ifndef ECMC_THREAD_TIMING_H
#define ECMC_THREAD_TIMING_H
#include <atomic>
#include <array>
#include <cstdint>
#include "ecmcDefinitions.h"

namespace ecmcThreadTiming {
using Snapshot = std::array<uint32_t,8>;
static_assert(ATOMIC_INT_LOCK_FREE==2,"Thread timing mailbox requires lock-free control");
struct Mailbox {
  std::atomic<unsigned> ready{0};
  Snapshot values{};
  // Single cyclic producer; no waits, allocation, or asyn calls.
  bool offer(const Snapshot &sample) {
    if (ready.load(std::memory_order_acquire)) return false;
    values=sample;
    ready.store(1,std::memory_order_release);
    return true;
  }
  // Single logger consumer. The producer cannot reuse the slot until copied.
  bool take(Snapshot &sample) {
    if (!ready.load(std::memory_order_acquire)) return false;
    sample=values;
    ready.store(0,std::memory_order_release);
    return true;
  }
};
inline Mailbox &mailbox() { static Mailbox value; return value; }
inline void reset(ecmcMainThreadDiag &diag) {
  diag.latency_min_ns=UINT32_MAX;
  diag.latency_max_ns=0;
  diag.period_min_ns=UINT32_MAX;
  diag.period_max_ns=0;
  diag.exec_min_ns=UINT32_MAX;
  diag.exec_max_ns=0;
  diag.send_min_ns=UINT32_MAX;
  diag.send_max_ns=0;
}
struct Window {
  unsigned interval=1, elapsed=0;
  bool enabled=false;
  void configure(bool active,unsigned cycles,ecmcMainThreadDiag &diag) {
    enabled=active;
    interval=cycles?cycles:1;
    elapsed=0;
    if(enabled) reset(diag);
  }
  bool tick(ecmcMainThreadDiag &diag,Mailbox &out,bool force=false) {
    if(!enabled) return false;
    if(elapsed<interval) ++elapsed;
    if(!force && elapsed<interval) return false;
    const Snapshot sample={{diag.latency_min_ns, diag.latency_max_ns, diag.period_min_ns, diag.period_max_ns, diag.exec_min_ns, diag.exec_max_ns, diag.send_min_ns, diag.send_max_ns}};
    if(!out.offer(sample)) return false; // retain extrema until the logger accepts them
    reset(diag);
    elapsed=0;
    return true;
  }
};
}
#endif
