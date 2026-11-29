#!/usr/bin/env python3
"""Test actual finite capture core without building ECMC or starting EPICS."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = r'''
#include "ecmcFastSampler.h"
#include <cassert>
#include <thread>
using Sampler = ecmcFastSampler<128>;
struct Signal { double value; bool valid; };
bool read(const void *p, double &out) noexcept {
  const auto *s=static_cast<const Signal *>(p);
  out=s->value; return s->valid;
}
int main() {
  Sampler s;
  Signal x{0,true}, y{0,true};
  Sampler::Config c{};
  c.channels=2; c.divisor=3; c.samples=4; c.timeoutCycles=10;
  c.sources[0]={&x,read}; c.sources[1]={&y,read};
  Sampler::Result r{};
  assert(!s.result(r) && !s.channel(0));
  auto bad=c; bad.timeoutCycles=9; assert(!s.arm(bad));
  bad=c; bad.channels=Sampler::MaxChannels+1; assert(!s.arm(bad));
  bad=c; bad.samples=129; assert(!s.arm(bad));
  assert(s.arm(c) && !s.arm(c));
  for(unsigned i=0;i<10;++i) {
    x.value=i; y.value=-2.*i; s.sampleRT(100+i);
  }
  assert(s.result(r) && r.state==Sampler::Complete);
  assert(r.samples==4 && r.firstCycle==100 && r.divisor==3);
  for(unsigned i=0;i<4;++i) {
    assert(s.channel(0)[i]==3.*i && s.channel(1)[i]==-6.*i);
  }
  assert(!s.channel(2) && !s.arm(c) && s.release());
  assert(s.arm(c)); s.sampleRT(200); s.requestStop(); s.sampleRT(201);
  assert(s.result(r) && r.state==Sampler::Stopped && r.samples==1);
  assert(s.release() && s.arm(c)); y.valid=false;
  s.sampleRT(300);
  assert(s.result(r) && r.state==Sampler::Invalid && r.samples==0 && r.invalidChannel==1);
  assert(s.release()); y.valid=true;
  assert(s.arm(c)); s.runtimeExitRT();
  assert(s.result(r) && r.state==Sampler::Stopped && r.samples==0);
  assert(s.release());
  static_assert(Sampler::MaxChannels==32,"32-channel contract");
  Sampler::Config full{};
  full.channels=32; full.samples=1; full.timeoutCycles=1;
  Signal signals[32]{};
  for(unsigned i=0;i<32;++i) { signals[i]={double(i),true}; full.sources[i]={&signals[i],read}; }
  assert(s.arm(full)); s.sampleRT(400);
  assert(s.result(r) && r.channels==32 && r.samples==1);
  for(unsigned i=0;i<32;++i) assert(s.channel(i)[0]==double(i));
  assert(!s.channel(32) && s.release());
  // Exercise release/acquire handoff between actual threads.
  std::thread producer([&] {
    for(unsigned run=0;run<1000;++run) {
      while(s.state()!=Sampler::Armed) std::this_thread::yield();
      for(unsigned i=0;i<10;++i) s.sampleRT(i);
    }
  });
  for(unsigned run=0;run<1000;++run) {
    assert(s.arm(c));
    while(!s.result(r)) std::this_thread::yield();
    assert(r.state==Sampler::Complete && r.samples==4);
    assert(s.release());
  }
  producer.join();
}
'''
with tempfile.TemporaryDirectory(prefix="ecmc-sampler-") as d:
    cpp, exe = Path(d)/"test.cpp", Path(d)/"test"
    cpp.write_text(source)
    subprocess.run([os.environ.get("CXX","c++"),"-std=c++17","-O2","-Wall","-Wextra","-Werror",
                    "-pthread","-fsanitize=address,undefined","-I",str(ROOT/"devEcmcSup/com"),
                    str(cpp),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print("Fast sampler finite capture, divisor, invalid sources, stop and handoff passed.")
