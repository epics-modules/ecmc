#ifndef ECMC_FAST_SAMPLER_BINDING_H
#define ECMC_FAST_SAMPLER_BINDING_H
#include "ecmcDataAccess.h"
#include "ecmcFastSampler.h"
#include "ecmcStreamBuffer.h"

// Non-RT owner of one immutable capture configuration. Source storage and
// descriptor mutations must be excluded by the caller for the entire capture.
// Retaining a descriptor alone does not establish that exclusion.
// All access to this owner except sampleRT is externally serialized.
template <std::size_t Capacity>
class ecmcFastSamplerBinding {
public:
  using Core = ecmcFastSampler<Capacity>;
  using Stream = ecmcStreamBuffer<(Capacity < 4096 ? Capacity : 4096)>;
  enum Mode { Numeric, Bit };
  struct Binding {
    std::shared_ptr<const ecmcDataAccess> access;
    Mode mode = Numeric;
    unsigned bit = 0;
  };
  using Bindings = std::array<Binding, Core::MaxChannels>;
  ecmcFastSamplerBinding() = default;
  ecmcFastSamplerBinding(const ecmcFastSamplerBinding &) = delete;
  ecmcFastSamplerBinding &operator=(const ecmcFastSamplerBinding &) = delete;

  // Called only under the existing source/configuration exclusion.
  bool arm(const Bindings &bindings, unsigned channels, unsigned divisor,
           unsigned samples, unsigned timeoutCycles) {
    if (state()!=Core::Idle || !channels || channels>Core::MaxChannels)
      return false;
    for (unsigned i=0;i<channels;++i)
      if (!supported(bindings[i])) return false;
    typename Core::Config config{};
    config.channels=channels; config.divisor=divisor;
    config.samples=samples; config.timeoutCycles=timeoutCycles;
    bindings_=bindings;
    for (unsigned i=0;i<channels;++i)
      config.sources[i]={&bindings_[i],read};
    if (core_.arm(config)) return true;
    bindings_=Bindings{};
    return false;
  }

  // Non-RT, with runtime admission closed to sampling. The consumer
  // must release all acquired blocks before rearming.
  bool armStream(const Bindings &bindings, unsigned channels,
                 unsigned divisor, unsigned samples) {
    if (state()!=Core::Idle || !channels || channels>Core::MaxChannels ||
        !divisor) return false;
    for (unsigned i=0;i<channels;++i)
      if (!supported(bindings[i])) return false;
    if (!stream_.configure(channels,samples)) return false;
    bindings_=bindings;
    streamDivisor_=divisor;
    streamCountdown_=0;
    streamInvalid_=Core::MaxChannels;
    streamStop_.store(false,std::memory_order_relaxed);
    streaming_=true;
    streamState_.store(Core::Armed,std::memory_order_release);
    return true;
  }
  void sampleRT(uint64_t cycle) noexcept {
    if (!streaming_) { core_.sampleRT(cycle); return; }
    if (streamStop_.load(std::memory_order_acquire)) {
      streamState_.store(Core::Stopped,std::memory_order_release);
      return;
    }
    streamState_.store(Core::Running,std::memory_order_relaxed);
    if (streamCountdown_) { --streamCountdown_; return; }
    streamCountdown_=streamDivisor_-1;
    if (!stream_.sample(cycle,[this](unsigned i,double &v) noexcept {
          if (read(&bindings_[i],v) && std::isfinite(v)) return true;
          streamInvalid_=i;
          return false;
        }))
      streamState_.store(Core::Invalid,std::memory_order_release);
  }
  void runtimeExitRT() noexcept {
    if (!streaming_) { core_.runtimeExitRT(); return; }
    const auto s=state();
    if (s==Core::Armed || s==Core::Running)
      streamState_.store(Core::Stopped,std::memory_order_release);
  }
  void requestStop() noexcept {
    if (streaming_) streamStop_.store(true,std::memory_order_release);
    else core_.requestStop();
  }
  typename Core::State state() const noexcept {
    return streaming_ ? static_cast<typename Core::State>(
      streamState_.load(std::memory_order_acquire)) : core_.state();
  }
  bool result(typename Core::Result &out) const noexcept {
    if (!streaming_) return core_.result(out);
    const auto s=state();
    if (s!=Core::Stopped && s!=Core::Invalid) return false;
    out={s,0,0,streamDivisor_,0,streamInvalid_};
    return true;
  }
  const double *channel(unsigned i) const noexcept {
    return streaming_ ? nullptr : core_.channel(i);
  }
  const typename Stream::Block *acquireBlock() noexcept {
    return streaming_ ? stream_.acquire() : nullptr;
  }
  void releaseBlock() noexcept { if (streaming_) stream_.release(); }
  bool release() noexcept {
    if (streaming_) {
      const auto s=state();
      if (s!=Core::Stopped && s!=Core::Invalid) return false;
      // All non-RT operations are serialized by the owner, which must
      // finish publishing and release the acquired slot before reset.
      streaming_=false;
      streamState_.store(Core::Idle,std::memory_order_relaxed);
    } else if (!core_.release()) return false;
    bindings_=Bindings{};
    return true;
  }

  static bool supported(const Binding &b) {
    const auto *a=b.access.get();
    if (!a || !a->data || a->numberReader || a->customValidity ||
        a->originOwner || a->exactUnsigned ||
        (a->validation!=ecmcDataAccess::NATIVE_ITEM &&
         a->validation!=ecmcDataAccess::DIRECT_STATUS))
      return false;
    const auto type=a->getDataType();
    const auto bits=a->getBits();
    if (b.mode==Bit) {
      return !a->positiveBoolean && type!=ECMC_EC_F32 && type!=ECMC_EC_F64 &&
             ecmcDataAccess::sizeOf(type)!=0 && bits>0 &&
             bits<=64 && b.bit<static_cast<unsigned>(bits);
    }
    if (b.mode!=Numeric) return false;
    switch(type) {
      case ECMC_EC_U8: case ECMC_EC_S8:
      case ECMC_EC_U16: case ECMC_EC_S16:
      case ECMC_EC_U32: case ECMC_EC_S32:
      case ECMC_EC_F32: case ECMC_EC_F64: return true;
      default: return false; // No implicit lossy 64-bit integer conversion.
    }
  }
private:
  static bool read(const void *context, double &out) noexcept {
    const auto &b=*static_cast<const Binding *>(context);
    const auto *a=b.access.get(); // no refcount operation
    if (!a->valid()) return false;
    if (b.mode==Bit) {
      uint64_t bit=0;
      if (a->readBit(static_cast<int>(b.bit),&bit)) return false;
      out=static_cast<double>(bit);
      return true;
    }
    return a->readDouble(&out)==0;
  }
  Bindings bindings_{};
  Core core_{};
  Stream stream_{};
  bool streaming_=false;
  unsigned streamDivisor_=1,streamCountdown_=0,streamInvalid_=Core::MaxChannels;
  std::atomic<unsigned> streamState_{Core::Idle};
  std::atomic<bool> streamStop_{false};
};
#endif
