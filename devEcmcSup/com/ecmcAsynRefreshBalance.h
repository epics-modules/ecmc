#ifndef ECMC_ASYN_REFRESH_BALANCE_H
#define ECMC_ASYN_REFRESH_BALANCE_H

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

// Startup-only bounded workload model; no hyperperiod or RT scheduler.
namespace ecmcAsynRefreshBalance {
struct Mode {
  bool balanced, slaves, axes;
  bool valid;
};
inline bool enabled(const char* value) { return value && std::strcmp(value,"1")==0; }
inline Mode mode(const char* setting,const char* balanced,const char* slaves,const char* axes) {
  if (setting) {
    if (std::strcmp(setting,"balanced")==0) return {true,false,false,true};
    if (std::strcmp(setting,"off")==0) return {false,false,false,true};
    if (std::strcmp(setting,"legacy")==0) return {false,true,true,true};
    return {false,false,false,false};
  }
  if (balanced || slaves || axes)
    return {enabled(balanced),enabled(slaves),enabled(axes),true};
  // Default to workload-aware startup balancing unless explicitly overridden.
  return {true,false,false,true};
}
struct Group {
  unsigned period;
  unsigned weight;
  unsigned phase;
};
inline void assign(std::vector<Group>& groups) {
  constexpr unsigned horizon=1024;
  std::vector<unsigned> order;
  for (unsigned i=0;i<groups.size();++i)
    if (groups[i].period>1 && groups[i].weight) order.push_back(i);
  std::stable_sort(order.begin(),order.end(),[&](unsigned a,unsigned b) {
    if (groups[a].weight!=groups[b].weight)
      return groups[a].weight>groups[b].weight;
    return groups[a].period<groups[b].period;
  });
  std::vector<uint64_t> load(horizon,0);
  for (unsigned i:order) {
    Group& g=groups[i];
    uint64_t bestPeak=UINT64_MAX,bestSum=UINT64_MAX;
    unsigned best=0;
    for (unsigned phase=0;phase<std::min(g.period,horizon);++phase) {
      uint64_t peak=0,sum=0;
      for (uint64_t t=phase;t<horizon;t+=g.period) {
        peak=std::max(peak,load[t]+g.weight);
        sum+=load[t];
      }
      if (peak<bestPeak || (peak==bestPeak && sum<bestSum)) {
        bestPeak=peak; bestSum=sum; best=phase;
      }
    }
    g.phase=best;
    for (uint64_t t=best;t<horizon;t+=g.period) load[t]+=g.weight;
  }
}
}
#endif
