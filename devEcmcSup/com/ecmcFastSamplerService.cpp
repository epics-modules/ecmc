#include "ecmcFastSamplerService.h"
#include "ecmcGlobalsExtern.h"
#include "ecmcAxisBase.h"
#include "asynPortDriver.h"
#include "epicsThread.h"
#include "epicsEnv.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>

ecmcSamplerRuntime ecmcSampler;
namespace {
using Core=ecmcSamplerRuntime::Core;
std::mutex control; // Never acquired by RT.
bool accepting=false;

// Restrict the first release to direct axis scalars. Do not expose arbitrary
// registered asyn data (some is asynchronously owned).
std::shared_ptr<const ecmcDataAccess> resolve(const std::string &name) {
  if (name.size()<5 || name.size()>96 || name.compare(0,2,"ax")) return {};
  const auto dot=name.find('.');
  if (dot==std::string::npos || dot<=2 || dot>8) return {};
  unsigned axis=0;
  for (size_t i=2;i<dot;++i) {
    if (name[i]<'0' || name[i]>'9') return {};
    axis=axis*10+unsigned(name[i]-'0');
    if (axis>=ECMC_MAX_AXES) return {};
  }
  const auto field=name.substr(dot+1);
  const char *allowed[]={"enc.actpos","traj.setpos","enc.actvel","traj.setvel",
      "cntrl.output","traj.targetpos","error","counter","traj.command","traj.cmddata"};
  if (std::none_of(std::begin(allowed),std::end(allowed),
                   [&](const char *v){return field==v;})) return {};
  if (!axis || !axes[axis]) return {};
  return axes[axis]->getDataSource(name.c_str());
}

class Port final: public asynPortDriver {
public:
  Port():asynPortDriver("ecmcSampler",1,
      asynInt32Mask|asynFloat64Mask|asynOctetMask|asynFloat64ArrayMask|asynDrvUserMask,
      asynInt32Mask|asynFloat64Mask|asynOctetMask|asynFloat64ArrayMask,
      ASYN_CANBLOCK,1,0,0) {
    add("SAMPLER_COMMAND",asynParamInt32,cmd_);
    add("SAMPLER_STATE",asynParamInt32,state_);
    add("SAMPLER_DIVISOR",asynParamInt32,divisor_);
    add("SAMPLER_SAMPLES",asynParamInt32,samples_);
    add("SAMPLER_COUNT",asynParamInt32,count_);
    add("SAMPLER_SESSION",asynParamInt32,session_);
    add("SAMPLER_RATE",asynParamFloat64,rate_);
    add("SAMPLER_INVALID_CHANNEL",asynParamInt32,invalid_);
    for (unsigned i=0;i<Core::MaxChannels;++i) {
      add(("SAMPLER_SOURCE"+std::to_string(i+1)).c_str(),asynParamOctet,source_[i]);
      add(("SAMPLER_DATA"+std::to_string(i+1)).c_str(),asynParamFloat64Array,data_[i]);
      setStringParam(source_[i],"");
    }
    setIntegerParam(divisor_,1);
    setIntegerParam(samples_,1000);
  }

  asynStatus writeOctet(asynUser *u,const char *value,size_t n,size_t *actual) override {
    if (!u || !value || !actual || n>96) return asynError;
    std::lock_guard<std::mutex> lock(control);
    if (ecmcSampler.state()!=Core::Idle) return asynError;
    for (unsigned i=0;i<Core::MaxChannels;++i) {
      if (u->reason!=source_[i]) continue;
      std::string name(value,n);
      while (!name.empty() && name.back()=='\0') name.pop_back();
      if (name.find('\0')!=std::string::npos) return asynError;
      names_[i]=name;
      setStringParam(source_[i],name.c_str());
      *actual=n;
      return asynSuccess;
    }
    return asynError;
  }
  asynStatus writeInt32(asynUser *u,epicsInt32 value) override {
    if (!u) return asynError;
    std::lock_guard<std::mutex> lock(control);
    const auto state=ecmcSampler.state();
    if (u->reason==divisor_ || u->reason==samples_) {
      if (state!=Core::Idle || value<=0 || value>65536) return asynError;
      if (u->reason==divisor_) divisorValue_=value;
      else samplesValue_=value;
      return setIntegerParam(u->reason,value);
    }
    if (u->reason!=cmd_) return asynError;
    if (value==0) { ecmcSampler.requestStop(); return asynSuccess; }
    if (value==2) return ecmcSampler.release()?asynSuccess:asynError;
    if (value!=1 || !accepting || state!=Core::Idle) return asynError;
    ecmcSamplerRuntime::Sampler::Bindings bindings{};
    unsigned channels=0;
    bool gap=false;
    for (const auto &name:names_) {
      if (name.empty()) { gap=true; continue; }
      if (gap) return asynError;
      auto source=resolve(name);
      if (!source) return asynError;
      bindings[channels++].access=std::move(source);
    }
    const uint64_t cycles=uint64_t(samplesValue_-1)*divisorValue_+1;
    // Limit active measurement to ten minutes, independent of client lifetime.
    if (!std::isfinite(mcuFrequency) || mcuFrequency<=0 ||
        cycles>mcuFrequency*600. || cycles>UINT32_MAX) return asynError;
    if (!ecmcSampler.arm(bindings,channels,divisorValue_,samplesValue_,
                         static_cast<unsigned>(cycles))) return asynError;
    rateValue_=mcuFrequency/divisorValue_;
    sessionValue_=sessionValue_==INT32_MAX?1:sessionValue_+1;
    return asynSuccess;
  }
  asynStatus readInt32(asynUser *u,epicsInt32 *value) override {
    if (!u || !value) return asynError;
    std::lock_guard<std::mutex> lock(control);
    Core::Result r{};
    const bool done=ecmcSampler.result(r);
    if (u->reason==state_) *value=ecmcSampler.state();
    else if (u->reason==count_) *value=done?r.samples:0;
    else if (u->reason==session_) *value=sessionValue_;
    else if (u->reason==invalid_) *value=done && r.state==Core::Invalid?int(r.invalidChannel+1):0;
    else if (u->reason==samples_) *value=samplesValue_;
    else if (u->reason==divisor_) *value=divisorValue_;
    else return asynError;
    return asynSuccess;
  }
  asynStatus readFloat64(asynUser *u,epicsFloat64 *value) override {
    if (!u || !value || u->reason!=rate_) return asynError;
    std::lock_guard<std::mutex> lock(control);
    *value=rateValue_;
    return asynSuccess;
  }
  asynStatus readFloat64Array(asynUser *u,epicsFloat64 *value,size_t max,size_t *actual) override {
    if (!u || !value || !actual) return asynError;
    std::lock_guard<std::mutex> lock(control);
    *actual=0;
    Core::Result r{};
    if (!ecmcSampler.result(r)) return asynError;
    for (unsigned i=0;i<Core::MaxChannels;++i) {
      if (u->reason!=data_[i]) continue;
      if (i>=r.channels) return asynError;
      if (max<r.samples) return asynError; // Never return a truncated capture.
      std::copy_n(ecmcSampler.channel(i),r.samples,value);
      *actual=r.samples;
      return asynSuccess;
    }
    return asynError;
  }
private:
  void add(const char *name,asynParamType type,int &id) {
    if (createParam(name,type,&id)!=asynSuccess) throw std::runtime_error(name);
  }
  int cmd_,state_,divisor_,samples_,count_,session_,rate_,invalid_;
  std::array<int,Core::MaxChannels> source_{},data_{};
  std::array<std::string,Core::MaxChannels> names_{};
  int divisorValue_=1,samplesValue_=1000,sessionValue_=0;
  double rateValue_=0.;
};
Port *port=nullptr;
}
int ecmcFastSamplerPortStart() {
  epicsEnvSet("ECMC_FAST_SAMPLER_LOAD", port ? "" : "#-");
  if (port) return 0;
  try {
    port=new Port;
    epicsEnvSet("ECMC_FAST_SAMPLER_LOAD", "");
    return 0;
  } catch (...) { return -1; }
}
void ecmcFastSamplerRuntimeOpen() {
  std::lock_guard<std::mutex> lock(control);
  accepting=port && ecmcSampler.open();
}
void ecmcFastSamplerRuntimeClose() {
  std::lock_guard<std::mutex> lock(control);
  accepting=false;
  if (!ecmcSampler.close())
    while (!ecmcSampler.closed()) epicsThreadSleep(.001);
}
