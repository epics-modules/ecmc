#!/usr/bin/env python3
"""Exercise production typed descriptors and sampler without a full IOC build."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]
SUP=ROOT/"devEcmcSup"
source=r'''
#include "ecmcFastSamplerBinding.h"
#include <cassert>
#include <limits>
using Sampler=ecmcFastSamplerBinding<16>;
template<typename T>
void setup(ecmcDataItem &item,T &value,ecmcEcDataType type) {
  item.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&value),sizeof(value));
  item.setEcmcDataType(type);
  item.setAllowWriteToEcmc(false);
}
int main() {
  Sampler s;
  double pos=1.25;
  float vel=-2.5f;
  int32_t signedValue=INT32_MIN;
  uint32_t status=UINT32_MAX;
  uint64_t wide=UINT64_MAX;
  ecmcDataItem p("position"),v("velocity"),i("signed"),u("status"),w("wide");
  setup(p,pos,ECMC_EC_F64); setup(v,vel,ECMC_EC_F32);
  setup(i,signedValue,ECMC_EC_S32); setup(u,status,ECMC_EC_U32);
  setup(w,wide,ECMC_EC_U64);
  Sampler::Bindings b{};
  b[0].access=p.getDataAccess(); b[1].access=v.getDataAccess();
  b[2].access=i.getDataAccess(); b[3].access=u.getDataAccess();
  b[4].access=w.getDataAccess();
  assert(!s.arm(b,5,1,2,2));
  b[4].mode=Sampler::Bit; b[4].bit=63;
  b[5].access=u.getDataAccess(); b[5].mode=Sampler::Bit; b[5].bit=32;
  assert(!s.arm(b,6,1,2,2));
  b[5].bit=0;
  assert(s.arm(b,6,1,2,2));
  assert(!s.arm(b,6,1,2,2));
  s.sampleRT(10); pos=2.5; status=0; s.sampleRT(11);
  Sampler::Core::Result r{};
  assert(s.result(r) && r.samples==2 && r.state==Sampler::Core::Complete);
  assert(s.channel(0)[0]==1.25 && s.channel(0)[1]==2.5);
  assert(s.channel(1)[0]==-2.5 && s.channel(2)[0]==INT32_MIN);
  assert(s.channel(3)[0]==UINT32_MAX && s.channel(4)[0]==1);
  assert(s.channel(5)[0]==1 && s.channel(5)[1]==0);
  assert(s.release());
  assert(s.arm(b,1,1,2,2));
  s.sampleRT(20); pos=std::numeric_limits<double>::quiet_NaN();
  s.sampleRT(21);
  assert(s.result(r) && r.state==Sampler::Core::Invalid && r.samples==1);
  assert(s.release()); pos=3.;
  assert(s.arm(b,1,1,2,2));
  // Serialized invalidation (not concurrent teardown).
  p.invalidateDataBindings();
  s.sampleRT(30);
  assert(s.result(r) && r.state==Sampler::Core::Invalid && r.samples==0);
  assert(s.release());
  assert(!s.arm(b,1,1,2,2));
  b[0].access=p.getDataAccess();
  assert(s.arm(b,1,1,2,2));
  s.runtimeExitRT();
  assert(s.result(r) && r.state==Sampler::Core::Stopped);
  assert(s.release());
}
'''
with tempfile.TemporaryDirectory() as d:
    cpp,exe=Path(d)/"test.cpp",Path(d)/"test"
    cpp.write_text(source)
    subprocess.run([os.environ.get("CXX","c++"),"-std=c++17","-O2","-Wall","-Wextra","-Werror",
                    "-fsanitize=address,undefined","-I"+str(SUP/"com"),"-I"+str(SUP/"main"),
                    str(cpp),str(SUP/"com/ecmcDataItem.cpp"),str(SUP/"com/ecmcDataAccess.cpp"),
                    "-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print("Typed fast sampler bindings passed.")
