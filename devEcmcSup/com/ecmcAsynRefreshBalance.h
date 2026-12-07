#ifndef ECMC_ASYN_REFRESH_BALANCE_H
#define ECMC_ASYN_REFRESH_BALANCE_H

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>
#include <string>
#include <cstdlib>
#include <cerrno>
#include <climits>
#include <cstdio>

// Startup-only bounded workload model; no hyperperiod or RT scheduler.
namespace ecmcAsynRefreshBalance {
struct Mode {
  bool balanced, slaves, axes;
  bool valid;
};
inline bool enabled(const char* value) { return value && std::strcmp(value,"1")==0; }
inline bool isIdBased(const char* setting) {
  return setting && (std::strcmp(setting, "id-based") == 0 ||
                     std::strcmp(setting, "legacy") == 0);
}
inline Mode mode(const char* setting,const char* balanced,const char* slaves,const char* axes) {
  if (setting) {
    if (std::strcmp(setting,"balanced")==0) return {true,false,false,true};
    if (std::strcmp(setting,"off")==0) return {false,false,false,true};
    if (isIdBased(setting)) return {false,true,true,true};
    return {false,false,false,false};
  }
  if (balanced || slaves || axes)
    return {enabled(balanced),enabled(slaves),enabled(axes),true};
  // Default to workload-aware startup balancing unless explicitly overridden.
  return {true,false,false,true};
}
// Explicit groups have a separate namespace from object names.
inline std::string groupKey(const std::string& object, int group) {
  return group < 0 ? object : "group:" + std::to_string(group);
}
inline bool parseGroup(const char* value, int& group) {
  group=-1;
  if (!value) return true;
  char* end=nullptr;
  errno=0;
  const long n=std::strtol(value,&end,10);
  if (errno || end==value || *end || n < -1 || n > INT_MAX) return false;
  group=static_cast<int>(n);
  return true;
}
// Parse canonical object paths or their parameter names. Non-RT only.
inline bool objectNumber(const char*& p, int& result) {
  if (*p<'0' || *p>'9') return false;
  result=0;
  do {
    const int digit=*p++-'0';
    if (result>(INT_MAX-digit)/10) return false;
    result=result*10+digit;
  } while (*p>='0' && *p<='9');
  return true;
}
inline bool objectGroupEnv(const char* name, bool parameter, char (&env)[64]) {
  if (!name) return false;
  const char* p=name;
  int axis=0,master=0,slave=0;
  if (std::strncmp(p,"ax",2)==0) {
    p+=2;
    if (!objectNumber(p,axis)) return false;
    std::snprintf(env,sizeof(env),"ECMC_ASYN_GROUP_AX%d",axis);
  } else if (std::strncmp(p,"ec",2)==0) {
    p+=2;
    if (!objectNumber(p,master) || std::strncmp(p,".s",2)!=0) return false;
    p+=2;
    if (!objectNumber(p,slave)) return false;
    std::snprintf(env,sizeof(env),"ECMC_ASYN_GROUP_EC%d_S%d",master,slave);
  } else return false;
  return parameter ? (*p=='.' && p[1]) : *p=='\0';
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
