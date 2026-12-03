#include "ecmcFastSamplerService.h"
#include "ecmcGlobalsExtern.h"
#include "ecmcAxisBase.h"
#include "ecmcAsynPortDriverUtils.h"
#include "ecmcIoConfig.h"
#include "asynPortDriver.h"
#include "epicsThread.h"
#include "epicsExit.h"
#include <thread>
#include "envDefs.h"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <limits>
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
std::condition_variable wakePublisher;

// Providers must keep their storage live and synchronize writes with the
// cyclic thread. The main asyn port lock serializes normal EPICS writes
// with cyclic value sampling, not sampler source resolution.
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
    add("SAMPLER_FRAME_MODE",asynParamInt32,frameMode_);
    setIntegerParam(frameMode_,0);
    add("SAMPLER_PUBLISH_RATE",asynParamInt32,publishRate_);
    add("SAMPLER_PUBLISH_RATE_ACT",asynParamFloat64,publishRateAct_);
    add("SAMPLER_SEQUENCE",asynParamFloat64,sequence_);
    add("SAMPLER_FIRST_CYCLE",asynParamFloat64,firstCycle_);
    add("SAMPLER_DROPPED",asynParamFloat64,dropped_);
    add("SAMPLER_COUNT",asynParamInt32,count_);
    add("SAMPLER_SESSION",asynParamInt32,session_);
    add("SAMPLER_RATE",asynParamFloat64,rate_);
    add("SAMPLER_INVALID_CHANNEL",asynParamInt32,invalid_);
    for (unsigned i=0;i<Core::MaxChannels;++i) {
      add(("SAMPLER_SOURCE"+std::to_string(i+1)).c_str(),asynParamOctet,source_[i]);
      add(("SAMPLER_DATA"+std::to_string(i+1)).c_str(),asynParamFloat64Array,data_[i]);
      add(("SAMPLER_FRAME"+std::to_string(i+1)).c_str(),asynParamFloat64Array,frame_[i]);
      setStringParam(source_[i],"");
    }
    setIntegerParam(divisor_,1);
    setIntegerParam(samples_,0);
    setIntegerParam(publishRate_,20);
  }

  // Called with control held, only after a valid start request.
  bool startPublisher() {
    if (shutdown_) return false;
    if (publisherThread_.joinable()) return true;
    try {
      publisherThread_=std::thread([this]{publisher();});
      return true;
    } catch (...) { return false; }
  }

  static void atExit(void *arg) {
    static_cast<Port *>(arg)->shutdownPublisher();
  }
  void shutdownPublisher() {
    {
      std::lock_guard<std::mutex> guard(control);
      accepting=false;
      shutdown_=true;
      ecmcSampler.requestStop();
      wakePublisher.notify_all();
    }
    // Do not hold control or an asyn port lock across join.
    if (publisherThread_.joinable()) publisherThread_.join();
  }

  asynStatus writeOctet(asynUser *u,const char *value,size_t n,size_t *actual) override {
    if (!u || !value || !actual || n>96) return asynError;
    std::lock_guard<std::mutex> lock(control);
    if (!prepareIdle()) return asynError;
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
    // Source metadata is stable during runtime. arm() holds the non-RT
    // control mutex, which also serializes runtime close before teardown.
    // Never acquire the main asyn port lock from the sampler.
    if (u->reason==cmd_ && value==1) return arm();
    std::lock_guard<std::mutex> lock(control);
    if (u->reason==frameMode_) {
      if (value<0 || value>1 || !prepareIdle()) return asynError;
      frameModeValue_=value;
      return setIntegerParam(frameMode_,value);
    }
    if (u->reason==divisor_ || u->reason==publishRate_) {
      if (value<=0 || value>(u->reason==divisor_?65536:100) || !prepareIdle()) return asynError;
      if (u->reason==divisor_) divisorValue_=value;
      else publishRateValue_=value;
      return setIntegerParam(u->reason,value);
    }
    if (u->reason!=cmd_) return asynError;
    if (value==0) { ecmcSampler.requestStop(); wakePublisher.notify_one(); return asynSuccess; }
    if (value==2) return prepareIdle()?asynSuccess:asynError;
    return asynError;
  }

private:
  asynStatus arm() {
    std::lock_guard<std::mutex> lock(control);
    rejectedChannel_=0;
    if (!accepting || shutdown_ || !prepareIdle()) return asynError;
    ecmcSamplerRuntime::Sampler::Bindings bindings{};
    unsigned channels=0;
    std::array<unsigned,Core::MaxChannels> slots{};
    for (unsigned slot=0; slot<names_.size(); ++slot) {
      const auto &name=names_[slot];
      if (name.empty()) continue;
      try {
        if (resolve(name, bindings[channels]) &&
            ecmcSamplerRuntime::Sampler::supported(bindings[channels])) {
          slots[channels++]=slot;
          continue;
        }
      } catch (...) {
        return asynError;
      }
      rejectedChannel_=static_cast<int>(slot+1);
      return asynError;
    }
    if (!channels || !std::isfinite(mcuFrequency) || mcuFrequency<=0) return asynError;
    const double rate=mcuFrequency/divisorValue_;
    const double requested=rate/publishRateValue_;
    if (!std::isfinite(requested) || requested>4096.5 || requested<0.5) return asynError;
    const unsigned samples=static_cast<unsigned>(std::lround(requested));
    if (!samples || samples>4096) return asynError;
    if (!startPublisher()) return asynError;
    if (!ecmcSampler.armStream(bindings,channels,divisorValue_,samples)) return asynError;
    activeSlots_=slots; activeChannels_=channels;
    samplesValue_=samples; rateValue_=rate;
    publishRateActValue_=rate/samples;
    countValue_=0; sequenceValue_=-1; firstCycleValue_=0; droppedValue_=0;
    latestCount_.fill(0);
    frameCount_.fill(0);
    sessionValue_=sessionValue_==INT32_MAX?1:sessionValue_+1;
    streamActive_=true;
    wakePublisher.notify_one();
    return asynSuccess;
  }
public:
  asynStatus readInt32(asynUser *u,epicsInt32 *value) override {
    if (!u || !value) return asynError;
    std::lock_guard<std::mutex> lock(control);
    Core::Result r{};
    const bool done=ecmcSampler.result(r);
    if (u->reason==state_) *value=ecmcSampler.state();
    else if (u->reason==count_) *value=countValue_;
    else if (u->reason==session_) *value=sessionValue_;
    else if (u->reason==invalid_)
      *value=done && r.state==Core::Invalid ? int(r.invalidChannel+1) : rejectedChannel_;
    else if (u->reason==samples_) *value=samplesValue_;
    else if (u->reason==divisor_) *value=divisorValue_;
    else if (u->reason==publishRate_) *value=publishRateValue_;
    else if (u->reason==frameMode_) *value=frameModeValue_;
    else return asynError;
    return asynSuccess;
  }
  asynStatus readFloat64(asynUser *u,epicsFloat64 *value) override {
    if (!u || !value) return asynError;
    std::lock_guard<std::mutex> lock(control);
    if (u->reason==rate_) *value=rateValue_;
    else if (u->reason==publishRateAct_) *value=publishRateActValue_;
    else if (u->reason==sequence_) *value=sequenceValue_;
    else if (u->reason==firstCycle_) *value=firstCycleValue_;
    else if (u->reason==dropped_) *value=droppedValue_;
    else return asynError;
    return asynSuccess;
  }
  asynStatus readFloat64Array(asynUser *u,epicsFloat64 *value,size_t max,size_t *actual) override {
    if (!u || !value || !actual) return asynError;
    std::lock_guard<std::mutex> lock(control);
    *actual=0;
    for (unsigned i=0;i<Core::MaxChannels;++i) {
      if (u->reason==frame_[i]) {
        if (max<frameCount_[i]) return asynError;
        std::copy_n(frames_[i].data(),frameCount_[i],value);
        *actual=frameCount_[i];
        return asynSuccess;
      }
      if (u->reason!=data_[i]) continue;
      if (max<latestCount_[i]) return asynError;
      std::copy_n(latest_[i].data(),latestCount_[i],value);
      *actual=latestCount_[i];
      return asynSuccess;
    }
    return asynError;
  }
private:
  // Caller holds control. The runtime gate may not yet acknowledge a stop;
  // release() verifies that no cyclic sample is in flight.
  bool prepareIdle() {
    const auto state=ecmcSampler.state();
    if (state==Core::Idle) return !streamActive_;
    if (state!=Core::Stopped && state!=Core::Invalid && state!=Core::Complete) return false;
    if (streamActive_) return false;
    return ecmcSampler.release();
  }

  // A single background thread. Never hold control while entering asyn
  // callbacks: normal device support enters through the asyn port lock.
  void publisher() {
    using Clock=std::chrono::steady_clock;
    for (;;) {
      std::unique_lock<std::mutex> ctl(control);
      wakePublisher.wait(ctl,[this]{return shutdown_ || streamActive_;});
      if (shutdown_) return;
      auto *block=ecmcSampler.acquireBlock();
      if (!block) {
        const auto state=ecmcSampler.state();
        if (state==Core::Stopped || state==Core::Invalid || state==Core::Complete) {
          streamActive_=false;
          continue;
        }
        wakePublisher.wait_for(ctl,std::chrono::milliseconds(1));
        continue;
      }
      const unsigned channels=activeChannels_;
      const bool framed=frameModeValue_!=0;
      const double session=sessionValue_, divisor=divisorValue_, rate=rateValue_;
      const auto slots=activeSlots_;
      const auto start=Clock::now();
      const double interval=1./publishRateActValue_;
      const unsigned groups=(channels+3)/4;
      countValue_=block->samples;
      sequenceValue_=static_cast<double>(block->sequence);
      firstCycleValue_=static_cast<double>(block->firstCycle);
      droppedValue_=static_cast<double>(block->dropped);
      ctl.unlock();
      for (unsigned group=0;group<groups;++group) {
        const auto due=start+std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(interval*group/groups));
        {
          std::unique_lock<std::mutex> guard(control);
          if (wakePublisher.wait_until(guard,due,[this]{return shutdown_;})) break;
        }
        if (lock()!=asynSuccess) continue;
        for (unsigned c=group*4;c<std::min(channels,(group+1)*4);++c) {
          const unsigned slot=slots[c];
          {
            std::lock_guard<std::mutex> guard(control);
            std::copy_n(block->data[c].data(),block->samples,latest_[slot].data());
            latestCount_[slot]=block->samples;
            if (framed) {
              auto &a=frames_[slot];
              a[0]=session; a[1]=static_cast<double>(block->sequence);
              a[2]=static_cast<double>(block->firstCycle); a[3]=rate;
              a[4]=divisor; a[5]=static_cast<double>(block->dropped);
              std::copy_n(block->data[c].data(),block->samples,a.data()+6);
              frameCount_[slot]=block->samples+6;
            }
          }
          // Select one callback format per session to keep callback load bounded.
          if (framed) doCallbacksFloat64Array(frames_[slot].data(),block->samples+6,frame_[slot],0);
          else doCallbacksFloat64Array(latest_[slot].data(),block->samples,data_[slot],0);
        }
        unlock();
      }
      ctl.lock();
      ecmcSampler.releaseBlock();
      if (shutdown_) { streamActive_=false; return; }
    }
  }
  void add(const char *name,asynParamType type,int &id) {
    if (createParam(name,type,&id)!=asynSuccess) throw std::runtime_error(name);
  }
  int cmd_,state_,divisor_,samples_,count_,session_,rate_,invalid_;
  int publishRate_,publishRateAct_,sequence_,firstCycle_,dropped_,frameMode_;
  int frameModeValue_=0;
  std::array<int,Core::MaxChannels> frame_{};
  std::array<unsigned,Core::MaxChannels> frameCount_{};
  std::array<std::array<double,4102>,Core::MaxChannels> frames_{};
  std::array<int,Core::MaxChannels> source_{},data_{};
  std::array<std::string,Core::MaxChannels> names_{};
  int divisorValue_=1,samplesValue_=0,sessionValue_=0,publishRateValue_=20;
  unsigned countValue_=0,activeChannels_=0;
  bool streamActive_=false;
  bool shutdown_=false; // protected by control; never accessed by RT
  std::thread publisherThread_;
  std::array<unsigned,Core::MaxChannels> activeSlots_{},latestCount_{};
  std::array<std::array<double,4096>,Core::MaxChannels> latest_{};
  double publishRateActValue_=0.,sequenceValue_=-1.,firstCycleValue_=0.,droppedValue_=0.;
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
    if (epicsAtExit(&Port::atExit,port)!=0) { port=nullptr; return -1; }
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
  wakePublisher.notify_one();
}
