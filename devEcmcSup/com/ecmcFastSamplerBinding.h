#ifndef ECMC_FAST_SAMPLER_BINDING_H
#define ECMC_FAST_SAMPLER_BINDING_H
#include "ecmcDataAccess.h"
#include "ecmcFastSampler.h"

// Non-RT owner of one immutable capture configuration. Source storage and
// descriptor mutations must be excluded by the caller for the entire capture.
// Retaining a descriptor alone does not establish that exclusion.
// All access to this owner except sampleRT is externally serialized.
template <std::size_t Capacity>
class ecmcFastSamplerBinding {
public:
  using Core = ecmcFastSampler<Capacity>;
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
    if (core_.state()!=Core::Idle || !channels || channels>Core::MaxChannels)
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

  void sampleRT(uint64_t cycle) noexcept { core_.sampleRT(cycle); }
  void runtimeExitRT() noexcept { core_.runtimeExitRT(); }
  void requestStop() noexcept { core_.requestStop(); }
  typename Core::State state() const noexcept { return core_.state(); }
  bool result(typename Core::Result &out) const noexcept { return core_.result(out); }
  const double *channel(unsigned i) const noexcept { return core_.channel(i); }
  bool release() noexcept {
    if (!core_.release()) return false;
    bindings_=Bindings{}; // shared ownership released only off RT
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
};
#endif
