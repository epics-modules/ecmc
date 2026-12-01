#!/usr/bin/env python3
"""Compare production PLC axis writes to the pre-optimization implementation."""
from pathlib import Path
import os
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] /
          'devEcmcSup/plc/ecmcPLCDataIF.cpp').read_text()
start = source.index('int ecmcPLCDataIF::writeAxis()')
production = source[start:source.index('\n}', start)+2]
legacy = "int ecmcPLCDataIF::writeAxis() {\n  ecmcAxisBase * const axis = axis_;\n  if (axis == NULL) {\n    return ERROR_PLC_AXIS_NULL;\n  }\n\n  // Write from PLC to Axis allowed?\n  if (!axis->getAllowCmdFromPLC() &&\n      (dataSourceAxis_ != ECMC_AXIS_DATA_ALLOW_PLC_WRITE)) {\n    return 0;\n  }\n\n  if (axis->getTraj() == NULL) {\n    return ERROR_PLC_TRAJ_NULL;\n  }\n\n  if (axis->getMon() == NULL) {\n    return ERROR_PLC_MON_NULL;\n  }\n  // Cache commonly used sub-objects once per PLC cycle call.\n  auto * const mon = axis->getMon();\n  auto * const seq = axis->getSeq();\n\n  // Only write commands if changed\n  switch (dataSourceAxis_) {\n  case ECMC_AXIS_DATA_NONE:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_AXIS_ID:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_SET:\n    return axis->setExtSetPos(data_);\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_ACT:\n    return axis->setExtActPos(data_);\n\n    break;\n\n  case ECMC_AXIS_DATA_CNTRL_ERROR:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_TARGET:\n    axis->setTargetPosAndCmd(data_);\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_ERROR:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_RAW:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_CNTRL_OUT:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_VEL_SET:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_VEL_ACT:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_VEL_SET_FF_RAW:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_VEL_SET_RAW:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_CYCLE_COUNTER:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_ERROR:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_COMMAND:\n    if (axis->getBlockCom()) {\n      return axis->setExternalCommandBlockedError();\n    }\n    return axis->setCommand((motionCommandTypes)data_);\n\n    break;\n\n  case ECMC_AXIS_DATA_CMD_DATA:\n    if (axis->getBlockCom()) {\n      return axis->setExternalCommandBlockedError();\n    }\n    return axis->setCmdData(static_cast<int>(data_));\n\n    break;\n\n  case ECMC_AXIS_DATA_SEQ_STATE:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_INTERLOCK_TYPE:\n    return mon->setPLCInterlock(data_ == 0,\n                                ECMC_PLC_INTERLOCK_DIR_BOTH);\n\n    break;\n\n  case ECMC_AXIS_DATA_TRAJ_SOURCE:\n\n    if (data_ >= 1) {\n      return seq->setTrajDataSourceType(ECMC_DATA_SOURCE_EXTERNAL);\n    } else {\n      return seq->setTrajDataSourceType(ECMC_DATA_SOURCE_INTERNAL);\n    }\n\n    break;\n\n  case ECMC_AXIS_DATA_ENC_SOURCE:\n\n    if (data_ >= 1) {\n      return axis->setEncDataSourceType(ECMC_DATA_SOURCE_EXTERNAL);\n    } else {\n      return axis->setEncDataSourceType(ECMC_DATA_SOURCE_INTERNAL);\n    }\n\n    break;\n\n  case ECMC_AXIS_DATA_ENABLE:\n    if (axis->getBlockCom() && data_ >= 1) {\n      return axis->setExternalCommandBlockedError();\n    }\n    return axis->setEnable(static_cast<bool>(data_));\n\n    break;\n\n  case ECMC_AXIS_DATA_ENABLED:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_EXECUTE:\n    if (axis->getBlockCom() && data_ >= 1) {\n      return axis->setExternalCommandBlockedError();\n    }\n    return axis->setExecute(static_cast<bool>(data_));\n\n    break;\n\n  case ECMC_AXIS_DATA_BUSY:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_AT_TARGET:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_HOMED:\n    axis->setAxisHomed(static_cast<bool>(data_));\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_LIMIT_BWD:\n    mon->setLimitSwitchBwdPLCOverrideValue(data_>0);\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_LIMIT_FWD:\n    mon->setLimitSwitchFwdPLCOverrideValue(data_>0);\n  return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_HOME_SWITCH:\n    mon->setHomeSwitchPLCOverrideValue(data_>0);\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_RESET:\n\n    if (data_) {\n      axis->errorReset();\n    }\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_VEL_TARGET_SET:\n    axis->setTargetVel(data_);\n    break;\n\n  case ECMC_AXIS_DATA_ACC_TARGET_SET:\n    axis->setAcc(data_);\n    break;\n\n  case ECMC_AXIS_DATA_DEC_TARGET_SET:\n    axis->setDec(data_);\n    break;\n\n  case ECMC_AXIS_DATA_SOFT_LIMIT_BWD:\n    mon->setSoftLimitBwd(data_);\n    break;\n\n  case ECMC_AXIS_DATA_SOFT_LIMIT_FWD:\n    mon->setSoftLimitFwd(data_);\n    break;\n\n  case ECMC_AXIS_DATA_SOFT_LIMIT_BWD_ENABLE:\n    mon->setEnableSoftLimitBwd(static_cast<bool>(data_));\n    break;\n\n  case ECMC_AXIS_DATA_SOFT_LIMIT_FWD_ENABLE:\n    mon->setEnableSoftLimitFwd(static_cast<bool>(data_));\n    break;\n\n  case ECMC_AXIS_DATA_TRAJ_DIRECTION:\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_ENC_HOMEPOS:\n    seq->setHomePosition(data_);\n    break;\n\n  case ECMC_AXIS_DATA_BLOCK_COM:\n    axis->setBlockCom(data_ >= 1);\n    break;\n\n  case ECMC_AXIS_DATA_INTERLOCK_BWD_TYPE:\n    return mon->setPLCInterlock(data_ == 0,\n                                ECMC_PLC_INTERLOCK_DIR_BWD);\n\n    break;\n\n  case ECMC_AXIS_DATA_INTERLOCK_FWD_TYPE:\n    return mon->setPLCInterlock(data_ == 0,\n                                ECMC_PLC_INTERLOCK_DIR_FWD);\n\n    break;\n\n  case ECMC_AXIS_DATA_ALLOW_PLC_WRITE:\n    return axis->setAllowCmdFromPLC(data_ >= 1);\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_SET_EXTERNAL:\n    return axis->setExtSetPos(data_);\n\n    break;\n\n  case ECMC_AXIS_DATA_POS_ACT_EXTERNAL:\n    return 0; // axis_->setExtActPos(data_);\n\n    break;\n\n  case ECMC_AXIS_DATA_CTRL_KP:\n\n    if (axisHasController_) {\n      axis->setCntrlKp(data_);\n    }\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_CTRL_KI:\n\n    if (axisHasController_) {\n      axis->setCntrlKi(data_);\n    }\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_CTRL_KD:\n\n    if (axisHasController_) {\n      axis->setCntrlKd(data_);\n    }\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_CTRL_KFF:\n\n    if (axisHasController_) {\n      axis->setCntrlKff(data_);\n    }\n    return 0;\n\n    break;\n\n  case ECMC_AXIS_DATA_MR_OFF:\n  case ECMC_AXIS_DATA_MR_DIRECTION:\n  case ECMC_AXIS_DATA_MR_LOADED:\n    return 0;\n\n  default:\n    return setErrorID(__FILE__,\n                      __FUNCTION__,\n                      __LINE__,\n                      ERROR_PLC_AXIS_DATA_TYPE_ERROR);\n\n    break;\n  }\n  return 0;\n}".replace('::writeAxis(', '::legacyWriteAxis(')
fixture = r'''
#include <cassert>
#include <cstddef>
#include <vector>
#include <initializer_list>
enum ecmcAxisDataType { ECMC_AXIS_DATA_NONE, ECMC_AXIS_DATA_AXIS_ID, ECMC_AXIS_DATA_POS_SET, ECMC_AXIS_DATA_POS_ACT, ECMC_AXIS_DATA_CNTRL_ERROR, ECMC_AXIS_DATA_POS_TARGET, ECMC_AXIS_DATA_POS_ERROR, ECMC_AXIS_DATA_POS_RAW, ECMC_AXIS_DATA_CNTRL_OUT, ECMC_AXIS_DATA_VEL_SET, ECMC_AXIS_DATA_VEL_ACT, ECMC_AXIS_DATA_VEL_SET_FF_RAW, ECMC_AXIS_DATA_VEL_SET_RAW, ECMC_AXIS_DATA_CYCLE_COUNTER, ECMC_AXIS_DATA_ERROR, ECMC_AXIS_DATA_COMMAND, ECMC_AXIS_DATA_CMD_DATA, ECMC_AXIS_DATA_SEQ_STATE, ECMC_AXIS_DATA_INTERLOCK_TYPE, ECMC_AXIS_DATA_TRAJ_SOURCE, ECMC_AXIS_DATA_ENC_SOURCE, ECMC_AXIS_DATA_ENABLE, ECMC_AXIS_DATA_ENABLED, ECMC_AXIS_DATA_EXECUTE, ECMC_AXIS_DATA_BUSY, ECMC_AXIS_DATA_AT_TARGET, ECMC_AXIS_DATA_HOMED, ECMC_AXIS_DATA_LIMIT_BWD, ECMC_AXIS_DATA_LIMIT_FWD, ECMC_AXIS_DATA_HOME_SWITCH, ECMC_AXIS_DATA_RESET, ECMC_AXIS_DATA_VEL_TARGET_SET, ECMC_AXIS_DATA_ACC_TARGET_SET, ECMC_AXIS_DATA_DEC_TARGET_SET, ECMC_AXIS_DATA_SOFT_LIMIT_BWD, ECMC_AXIS_DATA_SOFT_LIMIT_FWD, ECMC_AXIS_DATA_SOFT_LIMIT_BWD_ENABLE, ECMC_AXIS_DATA_SOFT_LIMIT_FWD_ENABLE, ECMC_AXIS_DATA_TRAJ_DIRECTION, ECMC_AXIS_DATA_ENC_HOMEPOS, ECMC_AXIS_DATA_BLOCK_COM, ECMC_AXIS_DATA_INTERLOCK_BWD_TYPE, ECMC_AXIS_DATA_INTERLOCK_FWD_TYPE, ECMC_AXIS_DATA_ALLOW_PLC_WRITE, ECMC_AXIS_DATA_POS_SET_EXTERNAL, ECMC_AXIS_DATA_POS_ACT_EXTERNAL, ECMC_AXIS_DATA_CTRL_KP, ECMC_AXIS_DATA_CTRL_KI, ECMC_AXIS_DATA_CTRL_KD, ECMC_AXIS_DATA_CTRL_KFF, ECMC_AXIS_DATA_MR_OFF, ECMC_AXIS_DATA_MR_DIRECTION, ECMC_AXIS_DATA_MR_LOADED, UNKNOWN };
enum motionCommandTypes { CMD_ZERO=0, CMD_ONE=1, CMD_TWO=2 };
enum { ECMC_PLC_INTERLOCK_DIR_BOTH, ECMC_PLC_INTERLOCK_DIR_BWD,
       ECMC_PLC_INTERLOCK_DIR_FWD, ECMC_DATA_SOURCE_EXTERNAL,
       ECMC_DATA_SOURCE_INTERNAL, ERROR_PLC_AXIS_NULL=100,
       ERROR_PLC_TRAJ_NULL, ERROR_PLC_MON_NULL, ERROR_PLC_AXIS_DATA_TYPE_ERROR };
struct ecmcAxisBase {
  bool allowed=true, blocked=false, trajectory=true, monitor=true;
  int trajCalls=0, monCalls=0, seqCalls=0;
  std::vector<double> trace;
  bool getAllowCmdFromPLC() { return allowed; }
  bool getBlockCom() { return blocked; }
  ecmcAxisBase *getTraj() { ++trajCalls; return trajectory?this:nullptr; }
  ecmcAxisBase *getMon() { ++monCalls; return monitor?this:nullptr; }
  ecmcAxisBase *getSeq() { ++seqCalls; return this; }
  template<typename... T> int record(int id,T... args) {
    trace.push_back(id);
    for(double v : std::initializer_list<double>{static_cast<double>(args)...}) trace.push_back(v);
    return id+200;
  }
  template<typename... T> int setExtSetPos(T... args) { return record(1, args...); }
  template<typename... T> int setExtActPos(T... args) { return record(2, args...); }
  template<typename... T> int setTargetPosAndCmd(T... args) { return record(3, args...); }
  template<typename... T> int setExternalCommandBlockedError(T... args) { return record(4, args...); }
  template<typename... T> int setCommand(T... args) { return record(5, args...); }
  template<typename... T> int setCmdData(T... args) { return record(6, args...); }
  template<typename... T> int setPLCInterlock(T... args) { return record(7, args...); }
  template<typename... T> int setTrajDataSourceType(T... args) { return record(8, args...); }
  template<typename... T> int setEncDataSourceType(T... args) { return record(9, args...); }
  template<typename... T> int setEnable(T... args) { return record(10, args...); }
  template<typename... T> int setExecute(T... args) { return record(11, args...); }
  template<typename... T> int setAxisHomed(T... args) { return record(12, args...); }
  template<typename... T> int setLimitSwitchBwdPLCOverrideValue(T... args) { return record(13, args...); }
  template<typename... T> int setLimitSwitchFwdPLCOverrideValue(T... args) { return record(14, args...); }
  template<typename... T> int setHomeSwitchPLCOverrideValue(T... args) { return record(15, args...); }
  template<typename... T> int errorReset(T... args) { return record(16, args...); }
  template<typename... T> int setTargetVel(T... args) { return record(17, args...); }
  template<typename... T> int setAcc(T... args) { return record(18, args...); }
  template<typename... T> int setDec(T... args) { return record(19, args...); }
  template<typename... T> int setSoftLimitBwd(T... args) { return record(20, args...); }
  template<typename... T> int setSoftLimitFwd(T... args) { return record(21, args...); }
  template<typename... T> int setEnableSoftLimitBwd(T... args) { return record(22, args...); }
  template<typename... T> int setEnableSoftLimitFwd(T... args) { return record(23, args...); }
  template<typename... T> int setHomePosition(T... args) { return record(24, args...); }
  template<typename... T> int setBlockCom(T... args) { return record(25, args...); }
  template<typename... T> int setAllowCmdFromPLC(T... args) { return record(26, args...); }
  template<typename... T> int setCntrlKp(T... args) { return record(27, args...); }
  template<typename... T> int setCntrlKi(T... args) { return record(28, args...); }
  template<typename... T> int setCntrlKd(T... args) { return record(29, args...); }
  template<typename... T> int setCntrlKff(T... args) { return record(30, args...); }
};
struct ecmcPLCDataIF {
  ecmcAxisBase *axis_;
  ecmcAxisDataType dataSourceAxis_;
  double data_;
  bool axisHasController_;
  int writeAxis();
  int legacyWriteAxis();
  int setErrorID(const char*,const char*,int,int error) { return error; }
};
'''
checks = r'''
int main() {
  for(int mask=0;mask<64;++mask) {
    for(auto source : {ECMC_AXIS_DATA_NONE, ECMC_AXIS_DATA_AXIS_ID, ECMC_AXIS_DATA_POS_SET, ECMC_AXIS_DATA_POS_ACT, ECMC_AXIS_DATA_CNTRL_ERROR, ECMC_AXIS_DATA_POS_TARGET, ECMC_AXIS_DATA_POS_ERROR, ECMC_AXIS_DATA_POS_RAW, ECMC_AXIS_DATA_CNTRL_OUT, ECMC_AXIS_DATA_VEL_SET, ECMC_AXIS_DATA_VEL_ACT, ECMC_AXIS_DATA_VEL_SET_FF_RAW, ECMC_AXIS_DATA_VEL_SET_RAW, ECMC_AXIS_DATA_CYCLE_COUNTER, ECMC_AXIS_DATA_ERROR, ECMC_AXIS_DATA_COMMAND, ECMC_AXIS_DATA_CMD_DATA, ECMC_AXIS_DATA_SEQ_STATE, ECMC_AXIS_DATA_INTERLOCK_TYPE, ECMC_AXIS_DATA_TRAJ_SOURCE, ECMC_AXIS_DATA_ENC_SOURCE, ECMC_AXIS_DATA_ENABLE, ECMC_AXIS_DATA_ENABLED, ECMC_AXIS_DATA_EXECUTE, ECMC_AXIS_DATA_BUSY, ECMC_AXIS_DATA_AT_TARGET, ECMC_AXIS_DATA_HOMED, ECMC_AXIS_DATA_LIMIT_BWD, ECMC_AXIS_DATA_LIMIT_FWD, ECMC_AXIS_DATA_HOME_SWITCH, ECMC_AXIS_DATA_RESET, ECMC_AXIS_DATA_VEL_TARGET_SET, ECMC_AXIS_DATA_ACC_TARGET_SET, ECMC_AXIS_DATA_DEC_TARGET_SET, ECMC_AXIS_DATA_SOFT_LIMIT_BWD, ECMC_AXIS_DATA_SOFT_LIMIT_FWD, ECMC_AXIS_DATA_SOFT_LIMIT_BWD_ENABLE, ECMC_AXIS_DATA_SOFT_LIMIT_FWD_ENABLE, ECMC_AXIS_DATA_TRAJ_DIRECTION, ECMC_AXIS_DATA_ENC_HOMEPOS, ECMC_AXIS_DATA_BLOCK_COM, ECMC_AXIS_DATA_INTERLOCK_BWD_TYPE, ECMC_AXIS_DATA_INTERLOCK_FWD_TYPE, ECMC_AXIS_DATA_ALLOW_PLC_WRITE, ECMC_AXIS_DATA_POS_SET_EXTERNAL, ECMC_AXIS_DATA_POS_ACT_EXTERNAL, ECMC_AXIS_DATA_CTRL_KP, ECMC_AXIS_DATA_CTRL_KI, ECMC_AXIS_DATA_CTRL_KD, ECMC_AXIS_DATA_CTRL_KFF, ECMC_AXIS_DATA_MR_OFF, ECMC_AXIS_DATA_MR_DIRECTION, ECMC_AXIS_DATA_MR_LOADED, UNKNOWN}) {
      for(double value : {0.,1.,2.}) {
        ecmcAxisBase a,b;
        a.allowed=b.allowed=mask&1;
        a.blocked=b.blocked=mask&2;
        a.trajectory=b.trajectory=mask&4;
        a.monitor=b.monitor=mask&8;
        ecmcPLCDataIF x{mask&16?&a:nullptr,source,value,bool(mask&32)};
        ecmcPLCDataIF y{mask&16?&b:nullptr,source,value,bool(mask&32)};
        assert(x.writeAxis()==y.legacyWriteAxis());
        assert(a.trace==b.trace);
      }
    }
  }
  ecmcAxisBase a;
  ecmcPLCDataIF x{&a,ECMC_AXIS_DATA_POS_SET_EXTERNAL,42.5,true};
  x.writeAxis();
  assert(a.trajCalls==1 && a.monCalls==1 && a.seqCalls==0);
  x.dataSourceAxis_=ECMC_AXIS_DATA_TRAJ_SOURCE;
  x.writeAxis();
  assert(a.seqCalls==1);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'write.cpp'
    exe=Path(directory)/'write'
    cpp.write_text(fixture+production+legacy+checks)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2',
                    '-Wall','-Wextra','-Werror',str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PLC axis write: legacy-equivalent dispatch, permissions, validation and command values.')
