#include "ecmcFastSamplerService.h"
#include "ecmcGlobalsExtern.h"
#include "ecmcAxisBase.h"
#include "ecmcAsynPortDriverUtils.h"
#include "ecmcIoConfig.h"
#include "asynPortDriver.h"
#include "epicsThread.h"
#include "envDefs.h"
#include <algorithm>
#include <array>
#include <charconv>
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

// Providers must keep their storage live and synchronize writes with the
// cyclic thread. The main asyn port lock serializes normal EPICS writes.
std::shared_ptr<const ecmcDataAccess> resolveAxisOrPlc(const std::string &name) {
  if (name.compare(0,5,"plcs.")==0)
    return plcs ? plcs->getSamplerDataSource(name.c_str()+5) : nullptr;
  if (name.size()<5 || name.size()>96 || name.compare(0,2,"ax")) return {};
  const auto dot=name.find('.');
  if (dot==std::string::npos || dot<=2 || dot>8) return {};
  unsigned axis=0;
  for (size_t i=2;i<dot;++i) {
    if (name[i]<'0' || name[i]>'9') return {};
    axis=axis*10+unsigned(name[i]-'0');
    if (axis>=ECMC_MAX_AXES) return {};
  }
  if (!axis || !axes[axis]) return {};
  auto source=axes[axis]->getDataSource(name.c_str());
  // External positions also have non-cyclic setters.
  if (source && (source->selector==ECMC_AXIS_DATA_POS_SET_EXTERNAL ||
                 source->selector==ECMC_AXIS_DATA_POS_ACT_EXTERNAL)) return {};
  return source;
}
bool resolve(const std::string &name, ecmcSamplerRuntime::Sampler::Binding &binding) {
  if (name.compare(0,2,"ec")==0 && name.find(".s")!=std::string::npos) {
    int master=-1, slave=-1, bit=-1;
    char alias[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
    std::string path=name;
    std::shared_ptr<ecmcDataAccess> access;
    if (parseEcPath(path.data(), &master, &slave, alias, &bit) || master<0 || slave<0 ||
        ecmcResolveIoEntry(master, slave, alias, access, true)) return false;
    binding.access=std::move(access);
    if (bit>=0) {
      binding.mode=ecmcSamplerRuntime::Sampler::Bit;
      binding.bit=static_cast<unsigned>(bit);
    }
    return true;
  }
  if (name.compare(0,2,"ax")==0) {
    const auto field=name.find('.');
    const auto separator=name.rfind('.');
    if (field!=std::string::npos && separator>field) {
      const auto word=name.substr(field+1, separator-field-1);
      if (word==ECMC_ASYN_AX_STATUS_NAME || word==ECMC_ASYN_AX_CONTROL_BIN_NAME) {
        const char *end=name.data()+name.size();
        unsigned bit=0;
        const auto parsed=std::from_chars(name.data()+separator+1, end, bit);
        if (parsed.ec!=std::errc{} || parsed.ptr!=end || bit>=32) return false;
        binding.access=resolveAxisOrPlc(name.substr(0,separator));
        binding.mode=ecmcSamplerRuntime::Sampler::Bit;
        binding.bit=bit;
        return static_cast<bool>(binding.access);
      }
    }
  }
  binding.access=resolveAxisOrPlc(name);
  return static_cast<bool>(binding.access);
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
    if (u->reason==cmd_ && value==1) {
      // Lock in the same order as a mode change on the main asyn port.
      // Only Start needs to inspect live provider metadata.
      auto *mainPort=asynPort;
      if (!mainPort || mainPort->lock()!=asynSuccess) return asynError;
      const auto unlock=[](ecmcAsynPortDriver *port) { port->unlock(); };
      const std::unique_ptr<ecmcAsynPortDriver, decltype(unlock)> guard(mainPort, unlock);
      return arm();
    }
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
    return asynError;
  }

private:
  asynStatus arm() {
    std::lock_guard<std::mutex> lock(control);
    rejectedChannel_=0;
    if (!accepting || ecmcSampler.state()!=Core::Idle) return asynError;
    ecmcSamplerRuntime::Sampler::Bindings bindings{};
    unsigned channels=0;
    bool gap=false;
    for (unsigned slot=0; slot<names_.size(); ++slot) {
      const auto &name=names_[slot];
      if (name.empty()) { gap=true; continue; }
      try {
        if (!gap && resolve(name, bindings[channels]) &&
            ecmcSamplerRuntime::Sampler::supported(bindings[channels])) {
          ++channels;
          continue;
        }
      } catch (...) {
        return asynError;
      }
      rejectedChannel_=static_cast<int>(slot+1);
      return asynError;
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
public:
  asynStatus readInt32(asynUser *u,epicsInt32 *value) override {
    if (!u || !value) return asynError;
    std::lock_guard<std::mutex> lock(control);
    Core::Result r{};
    const bool done=ecmcSampler.result(r);
    if (u->reason==state_) *value=ecmcSampler.state();
    else if (u->reason==count_) *value=done?r.samples:0;
    else if (u->reason==session_) *value=sessionValue_;
    else if (u->reason==invalid_)
      *value=done && r.state==Core::Invalid ? int(r.invalidChannel+1) : rejectedChannel_;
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
  int rejectedChannel_=0;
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
