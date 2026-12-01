#!/usr/bin/env python3
"""Test direct PLC double reads against the legacy sampling path."""
from pathlib import Path
import os
import subprocess
import tempfile

root=Path(__file__).resolve().parents[1]/'devEcmcSup'
source=(root/'plc/ecmcPLCDataIF.cpp').read_text()
def method(signature):
    start=source.index(signature)
    return source[start:source.index('\n}',start)+2]
bind=method('void ecmcPLCDataIF::bindAxisDoubleRead()')
read=method('int ecmcPLCDataIF::readAxis()')
legacy="int ecmcPLCDataIF::readAxis() {\n  if (!axis_) return ERROR_PLC_AXIS_NULL;\n  if (!axis_->getTraj()) return ERROR_PLC_TRAJ_NULL;\n  int error = axis_->readDataSource(dataSourceAxis_, &data_);\n  return error ? setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_PLC_AXIS_DATA_TYPE_ERROR) : 0;\n}".replace('::readAxis(', '::legacyReadAxis(')
fixture=r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <initializer_list>
enum ecmcAxisDataType { ECMC_AXIS_DATA_POS_SET, ECMC_AXIS_DATA_POS_ACT, ECMC_AXIS_DATA_CNTRL_ERROR, ECMC_AXIS_DATA_POS_TARGET, ECMC_AXIS_DATA_CNTRL_OUT, ECMC_AXIS_DATA_VEL_SET, ECMC_AXIS_DATA_VEL_ACT, ECMC_AXIS_DATA_VEL_SET_FF_RAW, ECMC_AXIS_DATA_POS_SET_EXTERNAL, ECMC_AXIS_DATA_POS_ACT_EXTERNAL, OTHER };
enum { ERROR_PLC_AXIS_NULL=1, ERROR_PLC_TRAJ_NULL=2, ERROR_PLC_AXIS_DATA_TYPE_ERROR=3 };
struct Status {
  double currentPositionSetpoint=0;
  double currentPositionActual=0;
  double cntrlError=0;
  double currentTargetPosition=0;
  double cntrlOutput=0;
  double currentVelocitySetpoint=0;
  double currentVelocityActual=0;
  double currentvelocityFFRaw=0;
  double externalTrajectoryPosition=0;
  double externalEncoderPosition=0;
};
struct Axis {
  Status status;
  bool trajectory=true;
  int genericCalls=0;
  Axis *getTraj() { return trajectory?this:nullptr; }
  Status *getAxisStatusDataPtr() { return &status; }
  int readDataSource(ecmcAxisDataType source,double *value) {
    ++genericCalls;
    switch(source) {
      case ECMC_AXIS_DATA_POS_SET: *value=status.currentPositionSetpoint; return 0;
      case ECMC_AXIS_DATA_POS_ACT: *value=status.currentPositionActual; return 0;
      case ECMC_AXIS_DATA_CNTRL_ERROR: *value=status.cntrlError; return 0;
      case ECMC_AXIS_DATA_POS_TARGET: *value=status.currentTargetPosition; return 0;
      case ECMC_AXIS_DATA_CNTRL_OUT: *value=status.cntrlOutput; return 0;
      case ECMC_AXIS_DATA_VEL_SET: *value=status.currentVelocitySetpoint; return 0;
      case ECMC_AXIS_DATA_VEL_ACT: *value=status.currentVelocityActual; return 0;
      case ECMC_AXIS_DATA_VEL_SET_FF_RAW: *value=status.currentvelocityFFRaw; return 0;
      case ECMC_AXIS_DATA_POS_SET_EXTERNAL: *value=status.externalTrajectoryPosition; return 0;
      case ECMC_AXIS_DATA_POS_ACT_EXTERNAL: *value=status.externalEncoderPosition; return 0;
      default: *value=42.5; return 0;
    }
  }
};
struct ecmcPLCDataIF {
  Axis *axis_;
  ecmcAxisDataType dataSourceAxis_;
  double data_=0;
  const double *axisDoubleRead_=nullptr;
  void bindAxisDoubleRead();
  int readAxis();
  int legacyReadAxis();
  int setErrorID(const char*,const char*,int,int error) { return error; }
};
void equal(double a,double b) {
  uint64_t x,y;
  std::memcpy(&x,&a,8); std::memcpy(&y,&b,8);
  assert(x==y);
}
'''
checks=r'''
int main() {
  Axis axis;
  for(auto source : {ECMC_AXIS_DATA_POS_SET, ECMC_AXIS_DATA_POS_ACT, ECMC_AXIS_DATA_CNTRL_ERROR, ECMC_AXIS_DATA_POS_TARGET, ECMC_AXIS_DATA_CNTRL_OUT, ECMC_AXIS_DATA_VEL_SET, ECMC_AXIS_DATA_VEL_ACT, ECMC_AXIS_DATA_VEL_SET_FF_RAW, ECMC_AXIS_DATA_POS_SET_EXTERNAL, ECMC_AXIS_DATA_POS_ACT_EXTERNAL, OTHER}) {
    ecmcPLCDataIF a{&axis,source}, b{&axis,source};
    a.bindAxisDoubleRead();
    assert(bool(a.axisDoubleRead_)==(source!=OTHER));
    for(double value:{0.,-0.,1.25,-10.5,
          std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity(),
          std::numeric_limits<double>::quiet_NaN()}) {
      axis.status.currentPositionSetpoint=value;
      axis.status.currentPositionActual=value;
      axis.status.cntrlError=value;
      axis.status.currentTargetPosition=value;
      axis.status.cntrlOutput=value;
      axis.status.currentVelocitySetpoint=value;
      axis.status.currentVelocityActual=value;
      axis.status.currentvelocityFFRaw=value;
      axis.status.externalTrajectoryPosition=value;
      axis.status.externalEncoderPosition=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0);
      assert(axis.genericCalls==calls+(source==OTHER));
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      // ExprTk works on the sampled value, not the axis storage.
      a.data_=123.5;
      if(a.axisDoubleRead_) equal(*a.axisDoubleRead_,value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.axis_=nullptr; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && a.readAxis()==ERROR_PLC_AXIS_NULL);
  }
  // Revalidation clears a previously selected fast path.
  ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_POS_ACT};
  a.bindAxisDoubleRead(); assert(a.axisDoubleRead_);
  a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
  assert(!a.axisDoubleRead_ && a.readAxis()==0 && a.data_==42.5);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'read.cpp'
    exe=Path(directory)/'read'
    cpp.write_text(fixture+bind+read+legacy+checks)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2',
                    '-Wall','-Wextra','-Werror',str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PLC direct double read: legacy values, snapshots, validation and fallback passed.')
