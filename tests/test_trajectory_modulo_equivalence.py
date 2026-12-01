#!/usr/bin/env python3
"""Verify trajectory modulo fast path against legacy floating-point behavior."""
from pathlib import Path
import os
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] /
          'devEcmcSup/motion/ecmcTrajectoryBase.cpp').read_text()
start = source.index('double ecmcTrajectoryBase::checkModuloPos(double pos)')
production = source[start:source.index('\n}', start)+2]
legacy = "double ecmcTrajectoryBase::checkModuloPos(double pos) {\n  // check modulo (allowed range 0..data_->control_.moduloRange)\n  double posSetTemp = pos;\n\n  if (data_->control_.moduloRange != 0) {\n    if (posSetTemp >= 0) {\n      posSetTemp = std::fmod(posSetTemp, data_->control_.moduloRange);\n    } else {\n      posSetTemp = std::fmod(posSetTemp, data_->control_.moduloRange) +\n                   data_->control_.moduloRange;\n    }\n  }\n\n  return posSetTemp;\n}".replace('::checkModuloPos(', '::legacyModuloPos(')
program = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
struct ecmcTrajectoryBase {
  struct Data { struct { double moduloRange; } control_; } data;
  Data *data_ = &data;
  double checkModuloPos(double);
  double legacyModuloPos(double);
};
void check(ecmcTrajectoryBase &t, double pos, double range) {
  t.data.control_.moduloRange = range;
  const double expected = t.legacyModuloPos(pos);
  const double actual = t.checkModuloPos(pos);
  if (std::isnan(expected)) assert(std::isnan(actual));
  else {
    uint64_t a,b;
    std::memcpy(&a,&actual,sizeof(a));
    std::memcpy(&b,&expected,sizeof(b));
    assert(a==b);
  }
}
''' + production + legacy + r'''
int main() {
  ecmcTrajectoryBase t;
  const double inf=std::numeric_limits<double>::infinity();
  const double nan=std::numeric_limits<double>::quiet_NaN();
  const double tiny=std::numeric_limits<double>::denorm_min();
  for (double range : {0.,-0.,360.,-360.,1.,tiny,inf,-inf,nan}) {
    for (double pos : {0.,-0.,1.,-1.,360.,-360.,720.,-720.,
         std::nextafter(360.,0.),std::nextafter(360.,inf),
         tiny,-tiny,inf,-inf,nan}) check(t,pos,range);
    if (std::isfinite(range)) {
      check(t,range,range);
      check(t,std::nextafter(range,0.),range);
      check(t,std::nextafter(range,inf),range);
    }
  }
  std::mt19937_64 rng(42);
  std::uniform_real_distribution<double> ranges(0.0001,1e6);
  std::uniform_real_distribution<double> ratios(-10.,10.);
  for(int i=0;i<100000;++i) {
    double range=ranges(rng);
    check(t,range*ratios(rng),range);
    check(t,range*0.5,range);
  }
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'modulo.cpp'
    exe=Path(directory)/'modulo'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2',
                    '-Wall','-Wextra','-Werror',str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Trajectory modulo: bitwise equivalence for finite values, boundaries, signed zero and nonfinite cases.')
