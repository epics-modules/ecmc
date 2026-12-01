#!/usr/bin/env python3
"""Test direct PLC scalar reads against the legacy sampling path."""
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
enum ecmcAxisDataType { ECMC_AXIS_DATA_POS_SET, ECMC_AXIS_DATA_POS_ACT, ECMC_AXIS_DATA_CNTRL_ERROR, ECMC_AXIS_DATA_POS_TARGET, ECMC_AXIS_DATA_CNTRL_OUT, ECMC_AXIS_DATA_VEL_SET, ECMC_AXIS_DATA_VEL_ACT, ECMC_AXIS_DATA_VEL_SET_FF_RAW, ECMC_AXIS_DATA_POS_SET_EXTERNAL, ECMC_AXIS_DATA_POS_ACT_EXTERNAL, ECMC_AXIS_DATA_AXIS_ID, ECMC_AXIS_DATA_ERROR, ECMC_AXIS_DATA_COMMAND, ECMC_AXIS_DATA_CMD_DATA, ECMC_AXIS_DATA_POS_RAW, ECMC_AXIS_DATA_VEL_SET_RAW, ECMC_AXIS_DATA_CYCLE_COUNTER, OTHER };
enum { ERROR_PLC_AXIS_NULL=1, ERROR_PLC_TRAJ_NULL=2, ERROR_PLC_AXIS_DATA_TYPE_ERROR=3 };
struct Status {
  int axisId=0;
  int errorCode=0;
  int command=0;
  int cmdData=0;
  int64_t currentPositionActualRaw=0;
  int64_t currentVelocitySetpointRaw=0;
  uint32_t cycleCounter=0;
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
      case ECMC_AXIS_DATA_AXIS_ID: *value=static_cast<double>(status.axisId); return 0;
      case ECMC_AXIS_DATA_ERROR: *value=static_cast<double>(status.errorCode); return 0;
      case ECMC_AXIS_DATA_COMMAND: *value=static_cast<double>(status.command); return 0;
      case ECMC_AXIS_DATA_CMD_DATA: *value=static_cast<double>(status.cmdData); return 0;
      case ECMC_AXIS_DATA_POS_RAW: *value=static_cast<double>(status.currentPositionActualRaw); return 0;
      case ECMC_AXIS_DATA_VEL_SET_RAW: *value=static_cast<double>(status.currentVelocitySetpointRaw); return 0;
      case ECMC_AXIS_DATA_CYCLE_COUNTER: *value=static_cast<double>(status.cycleCounter); return 0;
      default: *value=42.5; return 0;
    }
  }
};
struct ecmcPLCDataIF {
  Axis *axis_;
  ecmcAxisDataType dataSourceAxis_;
  double data_=0;
  const double *axisDoubleRead_=nullptr;
  const int *axisIntRead_=nullptr;
  const int64_t *axisInt64Read_=nullptr;
  const uint32_t *axisUint32Read_=nullptr;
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
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_AXIS_ID}, b{&axis,ECMC_AXIS_DATA_AXIS_ID};
    a.bindAxisDoubleRead();
    assert(a.axisIntRead_==&axis.status.axisId);
    for (int value : {std::numeric_limits<int>::min(), int(0), int(1), std::numeric_limits<int>::max()}) {
      axis.status.axisId=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.axisId==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_ERROR}, b{&axis,ECMC_AXIS_DATA_ERROR};
    a.bindAxisDoubleRead();
    assert(a.axisIntRead_==&axis.status.errorCode);
    for (int value : {std::numeric_limits<int>::min(), int(0), int(1), std::numeric_limits<int>::max()}) {
      axis.status.errorCode=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.errorCode==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_COMMAND}, b{&axis,ECMC_AXIS_DATA_COMMAND};
    a.bindAxisDoubleRead();
    assert(a.axisIntRead_==&axis.status.command);
    for (int value : {std::numeric_limits<int>::min(), int(0), int(1), std::numeric_limits<int>::max()}) {
      axis.status.command=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.command==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_CMD_DATA}, b{&axis,ECMC_AXIS_DATA_CMD_DATA};
    a.bindAxisDoubleRead();
    assert(a.axisIntRead_==&axis.status.cmdData);
    for (int value : {std::numeric_limits<int>::min(), int(0), int(1), std::numeric_limits<int>::max()}) {
      axis.status.cmdData=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.cmdData==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_POS_RAW}, b{&axis,ECMC_AXIS_DATA_POS_RAW};
    a.bindAxisDoubleRead();
    assert(a.axisInt64Read_==&axis.status.currentPositionActualRaw);
    for (int64_t value : {std::numeric_limits<int64_t>::min(), int64_t(0), int64_t(1), std::numeric_limits<int64_t>::max()}) {
      axis.status.currentPositionActualRaw=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.currentPositionActualRaw==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_VEL_SET_RAW}, b{&axis,ECMC_AXIS_DATA_VEL_SET_RAW};
    a.bindAxisDoubleRead();
    assert(a.axisInt64Read_==&axis.status.currentVelocitySetpointRaw);
    for (int64_t value : {std::numeric_limits<int64_t>::min(), int64_t(0), int64_t(1), std::numeric_limits<int64_t>::max()}) {
      axis.status.currentVelocitySetpointRaw=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.currentVelocitySetpointRaw==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
  }
  {
    ecmcPLCDataIF a{&axis,ECMC_AXIS_DATA_CYCLE_COUNTER}, b{&axis,ECMC_AXIS_DATA_CYCLE_COUNTER};
    a.bindAxisDoubleRead();
    assert(a.axisUint32Read_==&axis.status.cycleCounter);
    for (uint32_t value : {std::numeric_limits<uint32_t>::min(), uint32_t(0), uint32_t(1), std::numeric_limits<uint32_t>::max()}) {
      axis.status.cycleCounter=value;
      int calls=axis.genericCalls;
      assert(a.readAxis()==0 && axis.genericCalls==calls);
      assert(b.legacyReadAxis()==0);
      equal(a.data_,b.data_);
      a.data_=12.5;
      assert(axis.status.cycleCounter==value);
      axis.trajectory=false;
      assert(a.readAxis()==b.legacyReadAxis());
      axis.trajectory=true;
    }
    a.dataSourceAxis_=OTHER; a.bindAxisDoubleRead();
    assert(!a.axisDoubleRead_ && !a.axisIntRead_ && !a.axisInt64Read_ && !a.axisUint32Read_);
    assert(a.readAxis()==0 && a.data_==42.5);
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
print('PLC direct scalar read: legacy values, snapshots, validation and fallback passed.')
