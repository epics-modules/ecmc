#ifndef ECMC_THREAD_TIMING_H
#define ECMC_THREAD_TIMING_H
#include <atomic>
#include <array>
#include <cstdint>
#include "ecmcDefinitions.h"

namespace ecmcThreadTiming {
struct ExecutionGroup {
  uint64_t sum=0, count=0;
  uint32_t maximum=0;
  void record(uint32_t ns) {
    sum+=ns;
    ++count;
    if(ns>maximum) maximum=ns;
  }
};
// Only the cyclic producer installs a counter in its own thread-local slot.
inline uint32_t *&scalarRefreshCounter() {
  static thread_local uint32_t *counter=nullptr;
  return counter;
}
inline void noteScalarRefresh() {
  if (auto *counter=scalarRefreshCounter()) ++*counter;
}
struct WorkloadBucket {
  ExecutionGroup execution;
  ExecutionGroup dispatch;
};
inline unsigned workloadBucket(uint32_t refreshes) {
  return refreshes<10 ? 0 : refreshes<20 ? 1 : refreshes<50 ? 2 : refreshes<80 ? 3 : 4;
}
struct AsynProfile {
  bool enabled=false;
  ExecutionGroup dispatch;
  ExecutionGroup refreshCounts;
  std::array<ExecutionGroup,2> cycles{};
  std::array<WorkloadBucket,5> workload{};
  void record(uint32_t duration, uint32_t refreshes, bool dispatched, uint32_t dispatchNs) {
    if(!enabled) return;
    if(dispatched) dispatch.record(dispatchNs);
    refreshCounts.record(refreshes);
    cycles[refreshes ? 1 : 0].record(duration);
    auto &bucket=workload[workloadBucket(refreshes)];
    bucket.execution.record(duration);
    if(dispatched) bucket.dispatch.record(dispatchNs);
  }
  void reset() {
    dispatch={}; refreshCounts={}; cycles={}; workload={};
  }
};
struct Snapshot {
  std::array<uint32_t,8> extrema{};
  uint64_t executionSum = 0;
  uint64_t executionCount = 0;
  AsynProfile profile;
  std::array<ExecutionGroup,2> callbackGroups{};
};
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
  uint64_t executionSum=0, executionCount=0;
  std::array<ExecutionGroup,2> callbackGroups{};
  AsynProfile profile;
  void recordExecution(uint32_t ns, bool callbacks=false) {
    executionSum += ns;
    ++executionCount;
    callbackGroups[callbacks ? 1 : 0].record(ns);
  }
  void configure(unsigned cycles,ecmcMainThreadDiag &diag) {
    interval=cycles?cycles:1;
    elapsed=0;
    executionSum=executionCount=0;
    callbackGroups={};
    profile.reset();
    reset(diag);
  }
  bool tick(ecmcMainThreadDiag &diag,Mailbox &out,bool force=false) {
    if(elapsed<interval) ++elapsed;
    if(!force && elapsed<interval) return false;
    Snapshot sample;
    sample.extrema={{diag.latency_min_ns, diag.latency_max_ns, diag.period_min_ns, diag.period_max_ns, diag.exec_min_ns, diag.exec_max_ns, diag.send_min_ns, diag.send_max_ns}};
    sample.executionSum=executionSum;
    sample.executionCount=executionCount;
    sample.callbackGroups=callbackGroups;
    sample.profile=profile;
    if(!out.offer(sample)) return false; // retain extrema until the logger accepts them
    reset(diag);
    executionSum=executionCount=0;
    callbackGroups={};
    profile.reset();
    elapsed=0;
    return true;
  }
};
}
#endif
