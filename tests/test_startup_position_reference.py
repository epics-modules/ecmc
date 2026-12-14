#!/usr/bin/env python3
"""Exercise the production startup reference admission with controlled axis feedback."""
from pathlib import Path
import os
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / 'devEcmcSup/motion/ecmcAxisBase.cpp').read_text()
start = source.index('int ecmcAxisBase::executeStartupReference()')
end = source.index('// Ignore busy so that PVT', start)
method = source[start:end]
motor = (Path(__file__).resolve().parents[1] / 'devEcmcSup/motor/ecmcMotorRecordAxis.cpp').read_text()
home = motor.index('asynStatus ecmcMotorRecordAxis::home(')
mapping_start = motor.index('  if ((cmdData == ECMC_SEQ_HOME_SET_POS_2)', home)
mapping_end = motor.index('\n  // Home position', mapping_start)
mapping = motor[mapping_start:mapping_end]

fixture = r'''
#include <cassert>
#include <cmath>
#include <initializer_list>
constexpr int ERROR_AXIS_STARTUP_COMMANDS_HELD = 1, ECMC_CMD_HOMING = 2,
  ECMC_CMD_MOVEABS = 3, ECMC_DATA_SOURCE_INTERNAL = 0,
  ECMC_SEQ_HOME_USE_ENC_CFGS = 0, ECMC_SEQ_HOME_SET_POS = 15,\n  ECMC_SEQ_HOME_SET_POS_2 = 25,
  ECMC_ASYN_AX_CONTROL_BIN_ID = 0;
struct Encoder {
  bool ready = true, valid = true, configured = true;
  int sequence = 15;
  bool hwReady() { return ready; }
  bool checkAllDataValid() { return valid; }
  bool getHomeParamsValid() { return configured; }
  int getHomeSeqId() { return sequence; }
  double getHomePosition() { return 7; }
};
struct Seq { double position = 4; double getHomePosition() { return position; } };
struct Param { void refreshParamRT(int) {} };
struct ecmcAxisBase {
  Param param;
  struct {
    struct { int command = ECMC_CMD_HOMING, cmdData = 15;
      struct { int executeCmd = 1; } controlWord_; } control_;
    struct { bool startupFinsished = true; } status_;
    struct { bool etherCatMasterInterlock = false; } interlocks_;
    Param *axAsynParams_[1];
  } data_;
  Encoder encoder;
  Seq seq;
  bool inStartup = false, enable = false, enabled = false, busy = false,
    powerReady = true, autoEnableRequest_ = false, motionStartPending_ = false,
    homed = false;
  int trajSource = 0, encSource = 0, allowHome = 1, error = 0, executed = 0;
  double actual = 0;
  ecmcAxisBase() { data_.axAsynParams_[0] = &param; }
  bool getInStartupPhase() { return inStartup; }
  int getTrajDataSourceType() { return trajSource; }
  int getEncDataSourceType() { return encSource; }
  int getAllowHome() { return allowHome; }
  bool getEnable() { return enable; }
  bool getEnabledOnly() { return enabled; }
  bool getTrajBusy() { return busy; }
  Encoder *getPrimEnc() { return &encoder; }
  bool encoderPowerReady() { return powerReady; }
  int getErrorID() { return error; }
  Seq *getSeq() { return &seq; }
  int setPosition(double p) { actual = p; homed = true; return 0; }
  void bumpMotionCommandExecuteCounter() { ++executed; }
  int executeStartupReference();
};
'''
checks = '\nint motorHomeSequence(int cmdData) {\n' + mapping + '\nreturn cmdData;\n}\n' + r'''
int main() {
  // Motor-record sequence 25 must enter the same position-only path as 15.
  for (int sequence : {15, 25}) {
    ecmcAxisBase a;
    a.data_.control_.cmdData = motorHomeSequence(sequence);
    assert(a.executeStartupReference() == 0);
    assert(a.homed && a.actual == 4 && a.executed == 1);
    assert(!a.enable && !a.enabled && !a.busy);
    assert(!a.autoEnableRequest_ && !a.motionStartPending_);
    assert(a.data_.control_.controlWord_.executeCmd == 0);
  }
  assert(motorHomeSequence(1) == 1);
  for (int scenario = 0; scenario < 19; ++scenario) {
    ecmcAxisBase a;
    switch (scenario) {
      case 0: break;
      case 1: a.data_.control_.cmdData = 0; break;
      case 2: a.data_.control_.cmdData = 25; break;
      case 3: a.data_.control_.cmdData = 1; break;
      case 4: a.data_.control_.command = ECMC_CMD_MOVEABS; break;
      case 5: a.data_.status_.startupFinsished = false; break;
      case 6: a.inStartup = true; break;
      case 7: a.data_.interlocks_.etherCatMasterInterlock = true; break;
      case 8: a.trajSource = 1; break;
      case 9: a.encSource = 1; break;
      case 10: a.enable = true; break;
      case 11: a.enabled = true; break;
      case 12: a.encoder.valid = false; break;
      case 13: a.encoder.ready = false; break;
      case 14: a.powerReady = false; break;
      case 15: a.motionStartPending_ = true; break;
      case 16: a.data_.control_.cmdData = 0; a.encoder.sequence = 1; break;
      case 17: a.allowHome = 0; break;
      case 18: a.seq.position = NAN; break;
    }
    const int result = a.executeStartupReference();
    if (scenario < 2) {
      assert(result == 0 && a.homed && a.executed == 1);
      assert(a.actual == (scenario == 0 ? 4 : 7));
      assert(a.data_.control_.controlWord_.executeCmd == 0);
    } else {
      assert(result == ERROR_AXIS_STARTUP_COMMANDS_HELD && !a.homed && a.executed == 0);
    }
  }
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'check.cpp'
    exe = Path(directory) / 'check'
    cpp.write_text(fixture + method + checks)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-UNDEBUG', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
