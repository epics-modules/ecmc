#!/usr/bin/env python3
"""Test the real sampler runtime gate with actual ECMC scalar descriptors."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]
SUP=ROOT/"devEcmcSup"
source=r'''
#include "ecmcFastSamplerRuntime.h"
#include <cassert>
using Runtime=ecmcFastSamplerRuntime<8>;
int main() {
  Runtime r;
  double value=1.;
  ecmcDataItem item("position");
  item.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&value),sizeof(value));
  item.setEcmcDataType(ECMC_EC_F64);
  item.setAllowWriteToEcmc(false);
  Runtime::Sampler::Bindings b{};
  b[0].access=item.getDataAccess();
  Runtime::Core::Result out{};
  assert(!r.arm(b,1,1,2,2));
  r.tick(0);
  assert(r.open() && !r.open());
  assert(r.arm(b,1,2,2,3));
  r.tick(10); value=2.; r.tick(11); r.tick(12);
  assert(r.result(out) && out.state==Runtime::Core::Complete);
  assert(out.firstCycle==10 && out.samples==2 && r.channel(0)[1]==2.);
  assert(r.release() && r.arm(b,1,1,2,2));
  r.tick(20);
  assert(r.close() && r.closed());
  r.tick(21);
  assert(r.result(out) && out.state==Runtime::Core::Stopped && out.samples==1);
  assert(r.release() && r.open());
  assert(r.arm(b,1,1,2,2));
  r.exit();
  assert(r.closed() && r.result(out) && out.samples==0);
  assert(r.release());
  assert(r.open());
  assert(r.armStream(b,1,2,2));
  value=10.; r.tick(30); r.tick(31);
  value=11.; r.tick(32);
  auto block=r.acquireBlock();
  assert(block && block->firstCycle==30 && block->sequence==0);
  assert(block->samples==2 && block->data[0][0]==10. && block->data[0][1]==11.);
  value=12.; r.tick(33); r.tick(34); r.tick(35); r.tick(36);
  assert(block->data[0][0]==10.);
  r.releaseBlock();
  block=r.acquireBlock();
  assert(block && block->sequence==1 && block->firstCycle==34);
  r.releaseBlock();
  r.requestStop(); r.tick(37);
  assert(r.state()==Runtime::Core::Stopped);
  assert(r.release());
  assert(r.armStream(b,1,1,2));
  r.tick(40); r.exit();
  assert(r.closed() && r.state()==Runtime::Core::Stopped);
  assert(r.release());
  item.invalidateDataBindings();
  assert(r.open() && !r.arm(b,1,1,2,2));
  r.exit();
  assert(r.closed());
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
main=(SUP/"main/ecmcMainThread.cpp").read_text()
assert main.index("safetypluginError = safetyplugin->exeRTFunc") < main.index("ecmcSampler.tick(samplerCycle++)")
assert main.index("ecmcSampler.tick(samplerCycle++)") < main.index("updateAsynParams(0);",main.index("ecmcSampler.tick(samplerCycle++)"))
assert main.index("ecmcSampler.exit();") < main.index("appModeStat = ECMC_MODE_CONFIG;",main.index("ecmcSampler.exit();"))
# Source resolution must never take the main port lock used by the cyclic loop.
service=(SUP/"com/ecmcFastSamplerService.cpp").read_text()
assert "mainPort->lock()" not in service
assert "asynPort->lock()" not in service
arm=service[service.index("asynStatus arm()"):service.index("asynStatus readInt32(")]
assert arm.index("std::lock_guard<std::mutex> lock(control)") < arm.index("resolve(name,")
assert arm.index("!accepting") < arm.index("resolve(name,")
close=service[service.index("void ecmcFastSamplerRuntimeClose()"):]
assert close.index("lock(control)") < close.index("accepting=false") < close.index("ecmcSampler.close()")
exit_hook=main.index("ecmcSampler.exit();")
exit_unlock=main.index("heldAsynPort->unlock();",exit_hook)
exit_close=main.index("ecmcFastSamplerRuntimeClose();",exit_hook)
assert exit_unlock < exit_close < main.index("appModeStat = ECMC_MODE_CONFIG;",exit_hook)
print("Sampler runtime gate, finite capture, close/exit and cyclic hook ordering passed.")
