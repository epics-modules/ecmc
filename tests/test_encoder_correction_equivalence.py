#!/usr/bin/env python3
"""Compare the actual encoder correction block with the legacy equations."""
from pathlib import Path
import os
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] /
          'devEcmcSup/motion/ecmcEncoder.cpp').read_text()
start = source.index('  // Apply correction table if lookup table is enabled')
end = source.index('  // If first valid value', start)
production = source[start:end]
legacy = "  // Apply correction table if lookup table is enabled\n  if(lookupTableEnable_ && homed_ ){\n    if(lookupTableRange_ > 0) {  // if range is defined then use it\n      if(actPosLocal_>= 0) {\n        actPosLocal_ = actPosLocal_ - lookupTableScale_ * lookupTable_->getValue(fmod(actPosLocal_, lookupTableRange_));\n      } else {\n        actPosLocal_ = actPosLocal_ - lookupTableScale_ * lookupTable_->getValue(fmod(actPosLocal_, lookupTableRange_) + lookupTableRange_);\n      }\n    } else {\n      actPosLocal_ = actPosLocal_ - lookupTableScale_ * lookupTable_->getValue(actPosLocal_);\n    }\n  }\n\n"
fixture = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
using std::fmod;
struct Table {
  int calls=0;
  double last=0;
  double getValue(double pos) { ++calls; last=pos; return pos*0.0001; }
};
struct Encoder {
  bool lookupTableEnable_=true, homed_=true;
  double actPosLocal_=0, lookupTableRange_=0, lookupTableScale_=1;
  Table table;
  Table *lookupTable_=&table;
  void current() {
''' + production + r'''
  }
  void previous() {
''' + legacy + r'''
  }
};
void equal(double a,double b) {
  if(std::isnan(a)) { assert(std::isnan(b)); return; }
  uint64_t x,y;
  std::memcpy(&x,&a,sizeof(x));
  std::memcpy(&y,&b,sizeof(y));
  assert(x==y);
}
void check(double pos,double range,double scale,bool enabled,bool homed) {
  Encoder a,b;
  a.actPosLocal_=b.actPosLocal_=pos;
  a.lookupTableRange_=b.lookupTableRange_=range;
  a.lookupTableScale_=b.lookupTableScale_=scale;
  a.lookupTableEnable_=b.lookupTableEnable_=enabled;
  a.homed_=b.homed_=homed;
  a.current(); b.previous();
  assert(a.table.calls==b.table.calls);
  equal(a.table.last,b.table.last);
  equal(a.actPosLocal_,b.actPosLocal_);
}
int main() {
  const double inf=std::numeric_limits<double>::infinity();
  const double nan=std::numeric_limits<double>::quiet_NaN();
  const double tiny=std::numeric_limits<double>::denorm_min();
  for(double range:{0.,-1.,1.,360.,tiny,inf,nan})
    for(double pos:{0.,-0.,1.,-1.,360.,-360.,720.,-720.,tiny,-tiny,
                    std::nextafter(360.,0.),std::nextafter(360.,inf),inf,-inf,nan})
      for(double scale:{0.,1.,-2.})
        for(bool enabled:{false,true})
          for(bool homed:{false,true}) check(pos,range,scale,enabled,homed);
  std::mt19937_64 rng(42);
  std::uniform_real_distribution<double> ranges(0.001,1e6), ratios(-10.,10.);
  for(int i=0;i<100000;++i) {
    const double range=ranges(rng);
    check(range*ratios(rng),range,0.7,true,true);
    check(range*0.5,range,0.7,true,true);
  }
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'correction.cpp'
    exe=Path(directory)/'correction'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2',
                    '-Wall','-Wextra','-Werror',str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Encoder correction: legacy-equivalent lookup argument, call count and corrected position.')
