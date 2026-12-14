#!/usr/bin/env python3
"""Exercise production gate/producer dispatch and axis command guards without EPICS."""
# Expectation basis: DOC: startup hold/release contract; COMPAT: internal ordering.
# Rationale, sources and open questions: EXPECTATIONS.md
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup'
main = (root / 'main/ecmcMainThread.cpp').read_text()
axis = (root / 'motion/ecmcAxisBase.cpp').read_text()
header = (root / 'motion/ecmcAxisBase.h').read_text()
plc_mc = (root / 'plc/ecmcPLCTask_libMc.inc').read_text()
errors = (root / 'main/ecmcErrorsList.h').read_text()
error_decoder = (root / 'main/ecmcError.cpp').read_text()
plc_task = (root / 'plc/ecmcPLCTask.cpp').read_text()
assert '"mc_get_startup_commands_held("' in plc_mc
assert 'ecmcPLCTaskAddFunction("mc_get_startup_commands_held", mc_get_startup_commands_held)' in plc_task
group = (root / 'motion/ecmcAxisGroup.cpp').read_text()
master_slave = (root / 'motion/ecmcMasterSlaveStateMachine.cpp').read_text()


def between(source, begin, end):
    start = source.index(begin)
    return source[start:source.index(end, start)]


def method(source, signature):
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


# Compile the real command guards. Unrelated runtime validation after each guard
# is represented by counters so an early request cannot be silently queued.
guards = between(axis, 'int ecmcAxisBase::setExecute(bool execute) {',
                 '  // Auto enable if needed') + '''
  if (execute) ++motionRequests;
  return 0;
}
'''
guards += between(axis, 'int ecmcAxisBase::setExecute(bool execute, bool ignoreBusy) {',
                  '  // Keep coordination in command handling') + '''
  (void)ignoreBusy;
  if (execute) ++motionRequests;
  return 0;
}
'''
guards += between(axis, 'int ecmcAxisBase::setEnable(bool enable) {',
                  '  if (data_.status_.statusWord_.enable') + '''
  enabled = enable;
  return 0;
}
'''
guards += between(axis, 'void ecmcAxisBase::preExecute(bool masterOK) {',
                  '  if (ecmcStartupMotionHeld())') + '''
  (void)masterOK;
}
'''
startup_state = between(main, 'struct StartupState {', '}  // namespace')
release = between(main, '    if (startup.axisInitializationReleased && !startup.commandsReleased)',
                  '    const unsigned int globalMotionCommands')
producers = between(main, '    // Motion\n', '    // Enforce the global command')

stubs = r'''
#include <cassert>
#include <atomic>
#include <vector>
#include <cstring>
#include <ctime>
#include <cstdarg>
#include <cstdio>
#include "ecmcPluginProfile.h"
''' + errors + r'''
std::atomic<bool> startupCommandsHeld {true};
std::atomic<int> startupSharedBlockingAxis {-1};
bool ecmcStartupCommandsHeld() { return startupCommandsHeld.load(); }
void ecmcRtLoggerLogInfo(const char *, ...) {}
int waitWarnings = 0;
char lastErrorLog[512];
bool ecmcRtLoggerIsEnabled() { return true; }
void ecmcRtLoggerLogError(const char *format, ...) {
  ++waitWarnings;
  va_list args;
  va_start(args, format);
  std::vsnprintf(lastErrorLog, sizeof(lastErrorLog), format, args);
  va_end(args);
}
struct ecmcError {
  int error = 0;
  int getErrorID() const { return error; }
  int setErrorID(int value) { return error = value; }
  static const char *convertErrorIdToString(int errorId);
};
struct ecmcAxisBase : ecmcError {
  int setErrorID(int errorID);
  std::atomic<bool> motorRecordStartupReady_ {true};
  std::atomic<bool> startupCommandsReleased_ {false};
  std::atomic<const char *> startupHoldReason_ {"waiting for IOC/bus stabilization"};
  std::atomic<int> startupBlockingAxis_ {-1}, startupBlockingGroup_ {-1};
  const char *getStartupHoldReason() const;
  int getStartupBlockingAxis() const;
  int getStartupBlockingGroup() const;
  int id = 0;
  int getAxisID() { return id; }
  bool getStartupCommandsHeld() const;
  int executeStartupReference() { return ERROR_AXIS_STARTUP_COMMANDS_HELD; }
  bool inStartup = false, startupEnablePending_ = false, enabled = false;
  bool encoderPowerEnablePending_ = false;
  bool autoEnableRequest_ = false, motionStartPending_ = false;
  bool *motionStartDisableRequest_ = nullptr;
  int motionRequests = 0, samples = 0;
  int getTrajDataSourceType() { return 0; }
  bool motionCommandDisabled(int) { return false; }
  void ignoreMotionCommand(int) {}
  void setTargetVel(double) {}
  void setDec(double) {}
  void setAcc(double) {}
  int setCommand(int) { return 0; }
  int setCmdData(int) { return 0; }
  void setTargetPosAndCmd(double) {}

  struct { struct { bool enableAtStartup = true; struct { bool enableCmd = false; } controlWord_; } control_;
    struct {
      bool startupFinsished = false;
      int encoderCount = 1, axisId = 0;
      struct { bool inrealtime = true; } statusWord_;
    } status_;
  } data_;
  struct Hardware {
    bool ready = true, powerEnabled = false, powerReady = true, powerOff = false;
    bool hwReady() const { return ready; }
    bool getPowerEnable() const { return powerEnabled; }
    bool getPowerReady() const { return powerReady; }
    bool getPowerOff() const { return powerOff; }
  } encoder, drive;
  Hardware *encArray_[1] = {&encoder};
  Hardware *getPrimEnc() { return &encoder; }
  Hardware *getDrv() { return &drive; }
  bool getHwReady();
  const char *getHwNotReadyReason();
  bool getInStartupPhase() { return inStartup; }
  void execute(bool ok) { ++samples; preExecute(ok); }
  void setMRCnen(bool) {}
  int setExecute(bool);
  int setExecute(bool, bool);
  int setEnable(bool);
  void preExecute(bool);
'''
stubs += method(header, 'void setStartupHoldReason(const char *reason, int axis = -1, int group = -1)')
stubs += method(header, 'void setStartupCommandsReleased(bool released)')
stubs += method(header, 'bool getMotorRecordStartupReady() const')
stubs += method(header, 'void setMotorRecordStartupReady(bool ready)')
stubs += r'''
};
struct ecmcAxisGroup {
  std::vector<ecmcAxisBase *> axes_;
  bool getStartupReady() const;
  int getStartupBlockingAxis() const;
  bool inGroup(int id) { for (auto *axis : axes_) if (axis->getAxisID() == id) return true; return false; }
};
struct ecmcMasterSlaveStateMachine {
  ecmcAxisGroup *masterGrp_, *slaveGrp_;
  int calls = 0;
  int getIndex() const { return 2; }
  bool getStartupReady() const;
  int getStartupBlockingAxis() const;
  bool isMasterAxis(int id) const;
  void execute() { ++calls; }
};
struct Producer {
  bool hasPLC(int) const { return true; }
  void updateDataInputHealth(int) {}
  bool getStartupReady() const { return false; }
  bool isMasterAxis(int) const { return false; }
  int calls = 0, globalCalls = 0, axisCalls[5] = {};
  void executeRT(double) { ++calls; }
  void execute() { ++calls; }
  void execute(bool) { ++calls; ++globalCalls; }
  void execute(int id, bool) { ++calls; ++axisCalls[id]; }
  int exeRTFunc(int) { ++calls; return 0; }
};
struct IoDriver { bool timing = true; bool timingReady() { return timing; } } io;
bool ioActive = true, ecStat = true, additionalIoReady = true;
bool axisDataInputsConfigured[5] = {};
// ECMC_MAX_PLCS and ECMC_MAX_MST_SLVS_SMS are provided by ecmcDefinitions.h.
''' + startup_state + r'''
StartupState startup(true);
int i = 0, appModeCmd = 1;
double mcuPeriod = 1000000;
double ecTimeoutSeconds = 30;
std::atomic<bool> iocExitRequested {false};
ecmcAxisBase withRecord, withoutRecord;
Producer sequence, plc, pvt, plugin, cpp;
ecmcAxisGroup masterGroup, physicalGroup{{&withRecord,&withoutRecord}};
ecmcMasterSlaveStateMachine slave{&masterGroup,&physicalGroup};
Producer *pvtCtrl_ = &pvt, *plcs = &plc;
// Controlled dispatch membership; the production builder is tested in test_startup_gate.py.
struct {
  int activeAxisCount = 2;
  ecmcAxisBase *activeAxes[5] = {&withRecord, &withoutRecord};
  int activeAxisPlcId[5] = {0, 1, 2, 3, 4};
  Producer *activeMotionSeqs[1] = {&sequence};
  ecmcMasterSlaveStateMachine *activeMasterSlaves[2] = {&slave};
  Producer *activePlugins[1] = {&plugin};
  int activePluginIds[1] = {0};
  Producer *activeCppLogics[1] = {&cpp};
  int activeMotionSeqCount = 1, activeMasterSlaveCount = 1;
  int activePluginCount = 1, activeCppLogicCount = 1;
} runtime;
int controllerError = 0, pluginsError = 0, cppLogicError = 0;
'''
tests = r'''
int totalProducerCalls() {
  return sequence.calls + pvt.calls + slave.calls;
}
int main() {
  // PLCs remain held until common IOC/bus stabilization.
  tick();
  assert(plc.globalCalls == 0 && plc.axisCalls[0] == 0 && plc.axisCalls[1] == 0);
  assert(plugin.calls == 0 && cpp.calls == 0);
  startup.axisInitializationReleased = true;
  // Only a loaded motor record registers a pending handshake. A native axis or
  // a driver axis with no loaded record starts ready and cannot deadlock startup.
  assert(withoutRecord.getMotorRecordStartupReady());
  withRecord.setMotorRecordStartupReady(false);
  withoutRecord.id = 1;
  withRecord.enabled = true; // A prior command cannot survive its own hold.
  withRecord.startupEnablePending_ = true;
  ecTimeoutSeconds = .002;
  for (int n = 0; n < 3; ++n) {
    assert(mc_get_startup_commands_held(0) == 1);
    assert(withRecord.setEnable(true) == ERROR_AXIS_STARTUP_COMMANDS_HELD);
    assert(withRecord.setExecute(true) == ERROR_AXIS_STARTUP_COMMANDS_HELD);
    assert(withRecord.setExecute(true, true) == ERROR_AXIS_STARTUP_COMMANDS_HELD);
    assert(withRecord.setExecute(false) == 0);
    assert(withRecord.setEnable(false) == 0);
    tick();
    assert(!startup.commandsReleased && totalProducerCalls() == 0);
    assert(!withRecord.enabled);
    assert(mc_get_startup_commands_held(1) == 0);
    assert(withoutRecord.setEnable(true) == 0);
    assert(withoutRecord.setExecute(true) == 0);
  }
  assert(!strcmp(withRecord.getStartupHoldReason(),"waiting for motor-record startup handshake"));
  assert(withRecord.getStartupBlockingAxis() == 0);
  assert(!strcmp(withoutRecord.getStartupHoldReason(),"released"));
  assert(withoutRecord.getStartupBlockingAxis() == -1);
  assert(plc.axisCalls[0] == 3 && plc.axisCalls[1] == 3 && plc.globalCalls == 3);
  assert(plugin.calls == 3 && cpp.calls == 3);
  assert(waitWarnings >= 2); // Timeout reports hold and blocking slot without release.
  assert(withRecord.samples == 4 && withRecord.motionRequests == 0);
  assert(withRecord.startupEnablePending_); // Preserve configured startup enable.
  withRecord.setMotorRecordStartupReady(true); // Full motor handshake finished.
  ecStat = false;
  tick();
  assert(!startup.commandsReleased && totalProducerCalls() == 0);
  ecStat = true; io.timing = false;
  tick();
  assert(!startup.commandsReleased && totalProducerCalls() == 0);
  io.timing = true;
  tick();
  assert(startup.commandsReleased && !ecmcStartupCommandsHeld());
  assert(mc_get_startup_commands_held(0) == 0);
  assert(!strcmp(withRecord.getStartupHoldReason(), "released"));
  assert(sequence.calls == 1 && plc.globalCalls == 6 && pvt.calls == 1);
  assert(slave.calls == 1 && plugin.calls == 6 && cpp.calls == 6);
  assert(withRecord.enabled && !withRecord.startupEnablePending_);
  assert(withRecord.motionRequests == 0); // No rejected motion was replayed.
  assert(withRecord.setExecute(true) == 0 && withRecord.motionRequests == 1);
  // No loaded motor records: axis initialization alone is sufficient.
  withRecord.setStartupCommandsReleased(false);
  withoutRecord.setStartupCommandsReleased(false);
  startup.commandsReleased = false; startupCommandsHeld = true;
  withRecord.inStartup = true;
  tick();
  assert(!startup.commandsReleased);
  withRecord.inStartup = false;
  tick();
  assert(startup.commandsReleased);
  // A runtime fault is handled normally; this startup gate never auto-resets it.
  ecStat = false;
  tick();
  assert(startup.commandsReleased);
  // Mirror-like ownership: one physical axis may run while another waits.
  // Only the virtual master waits for both. A separate ready group also runs.
  ecmcAxisBase virtualAxis, otherMaster, otherPhysical;
  virtualAxis.id = 2; otherMaster.id = 3; otherPhysical.id = 4;
  ecmcAxisGroup otherMasters{{&otherMaster}}, otherSlaves{{&otherPhysical}};
  ecmcMasterSlaveStateMachine otherGroup{&otherMasters,&otherSlaves};
  masterGroup.axes_.push_back(&virtualAxis);
  runtime.activeAxes[2] = &virtualAxis; runtime.activeAxes[3] = &otherMaster;
  runtime.activeAxes[4] = &otherPhysical; runtime.activeAxisCount = 5;
  runtime.activeMasterSlaves[1] = &otherGroup; runtime.activeMasterSlaveCount = 2;
  for (auto *axis : runtime.activeAxes) axis->setStartupCommandsReleased(false);
  startupCommandsHeld = true; startup = StartupState(true);
  startup.axisInitializationReleased = true; ecStat = true;
  withRecord.inStartup = true;
  withRecord.encoder.ready = false;
  assert(!withRecord.getHwReady());
  assert(!strcmp(withRecord.getHwNotReadyReason(), "primary encoder not ready"));
  withRecord.encoder.powerEnabled = true;
  withRecord.encoder.powerReady = false;
  assert(!strcmp(withRecord.getHwNotReadyReason(), "waiting for encoder power readiness"));
  withRecord.encoder.powerReady = true;
  assert(!strcmp(withRecord.getHwNotReadyReason(), "power-managed encoder not ready"));
  withRecord.encoder.ready = true;
  withRecord.drive.ready = false;
  const int oldShared = totalProducerCalls(), oldGroup = slave.calls;
  const int oldPlugin = plugin.calls, oldCpp = cpp.calls;
  const int oldGlobalPlc = plc.globalCalls, oldAxisPlc = plc.axisCalls[0];
  tick();
  assert(!startup.commandsReleased && totalProducerCalls() == oldShared);
  assert(plc.globalCalls == oldGlobalPlc + 1 && plc.axisCalls[0] == oldAxisPlc + 1);
  assert(plugin.calls == oldPlugin + 1 && cpp.calls == oldCpp + 1);
  assert(plc.axisCalls[2] == 1); // Virtual axis PLC also runs before group release.
  assert(!withoutRecord.getStartupCommandsHeld() && withoutRecord.setEnable(true) == 0);
  assert(!withRecord.enabled && withRecord.getStartupCommandsHeld());
  assert(!strcmp(withRecord.getStartupHoldReason(), "drive not ready"));
  withRecord.drive.ready = true;
  assert(withRecord.getHwReady());
  assert(virtualAxis.getStartupCommandsHeld() && virtualAxis.setEnable(true) == ERROR_AXIS_STARTUP_COMMANDS_HELD);
  assert(!strcmp(virtualAxis.getStartupHoldReason(),"waiting for master/slave group startup"));
  assert(virtualAxis.getStartupBlockingAxis() == 0 && virtualAxis.getStartupBlockingGroup() == 2);
  assert(slave.calls == oldGroup && otherGroup.calls == 1);
  assert(!otherMaster.getStartupCommandsHeld() && !otherPhysical.getStartupCommandsHeld());
  withRecord.inStartup = false;
  tick();
  assert(startup.commandsReleased && !virtualAxis.getStartupCommandsHeld());
  assert(virtualAxis.getStartupBlockingAxis() == -1 && virtualAxis.getStartupBlockingGroup() == -1);

  // Real PLC wrappers consume the rejected rising edge. Keeping execute
  // high across release must not silently start a move.
  startupCommandsHeld = true;
  withRecord.setStartupCommandsReleased(false);
  assert(withRecord.getStartupCommandsHeld());
  const int before = withRecord.motionRequests;
  assert(mc_move_abs(0,0,1,1,1,1)==0);
  assert(mc_move_abs(0,1,1,1,1,1)==ERROR_AXIS_STARTUP_COMMANDS_HELD);
  assert(mc_move_rel(0,1,1,1,1,1)==ERROR_AXIS_STARTUP_COMMANDS_HELD);
  assert(mc_move_vel(0,1,1,1,1)==ERROR_AXIS_STARTUP_COMMANDS_HELD);
  assert(withRecord.motionRequests==before);
  withRecord.setStartupCommandsReleased(true);
  startupCommandsHeld = false;
  assert(!withRecord.getStartupCommandsHeld());
  assert(mc_move_abs(0,1,1,1,1,1)==0);
  assert(mc_move_rel(0,1,1,1,1,1)==0);
  assert(mc_move_vel(0,1,1,1,1)==0);
  assert(withRecord.motionRequests==before);
  assert(mc_move_abs(0,0,1,1,1,1)==0);
  assert(mc_move_abs(0,1,1,1,1,1)==0);
  assert(withRecord.motionRequests==before+1);
  static_assert(ERROR_AXIS_STARTUP_COMMANDS_HELD == 0x14332);

  // Verify the operator-facing message and the stable hardware error ID.
  static_assert(ERROR_AXIS_STARTUP_COMMANDS_HELD != ERROR_AXIS_BUSY);
  assert(!strcmp(ecmcError::convertErrorIdToString(ERROR_AXIS_STARTUP_COMMANDS_HELD),
                 "ERROR_AXIS_STARTUP_COMMANDS_HELD"));
  withRecord.data_.status_.axisId = 6;
  withRecord.encoder.powerEnabled = false;
  withRecord.encoder.ready = false;
  assert(withRecord.setErrorID(ERROR_AXIS_HW_NOT_READY) == ERROR_AXIS_HW_NOT_READY);
  assert(strstr(lastErrorLog, "Axis[6]: ERROR_AXIS_HW_NOT_READY (0x1432d): primary encoder not ready."));
  const int previousLogs = waitWarnings;
  withRecord.setErrorID(ERROR_AXIS_HW_NOT_READY);
  assert(waitWarnings == previousLogs);
  withRecord.setErrorID(0);
  withRecord.encoder.ready = true;
  withRecord.drive.ready = false;
  withRecord.setErrorID(ERROR_AXIS_HW_NOT_READY);
  assert(strstr(lastErrorLog, "Axis[6]: ERROR_AXIS_HW_NOT_READY (0x1432d): drive not ready."));
  withRecord.setErrorID(ERROR_AXIS_BUSY);
  assert(strstr(lastErrorLog, "Axis[6]: ERROR_AXIS_BUSY (0x1431c)."));
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp, exe = Path(directory) / 'execution_gate.cpp', Path(directory) / 'execution_gate'
    logic = ''.join(method(axis, signature) for signature in (
        'bool ecmcAxisBase::getStartupCommandsHeld() const',
        'const char *ecmcAxisBase::getStartupHoldReason() const',
        'int ecmcAxisBase::getStartupBlockingAxis() const',
        'int ecmcAxisBase::getStartupBlockingGroup() const'))
    logic += r"""
ecmcAxisBase *axes[] = {&withRecord, &withoutRecord};
#define CHECK_PLC_AXIS_RETURN_IF_ERROR(index) if (index < 0 || index > 1) return -1
#define CHECK_PLC_AXIS_COM_ALLOWED_RETURN_IF_ERROR(index) do {} while (0)
double mc_errorCode=0;
bool statLastAxesExecuteAbs_[2]={}, statLastAxesExecuteRel_[2]={}, statLastAxesExecuteVel_[2]={};

"""
    logic += method(error_decoder, 'const char * ecmcError::convertErrorIdToString(')
    logic += method(axis, 'int ecmcAxisBase::setErrorID(int errorID)')
    logic += method(axis, 'bool ecmcAxisBase::getHwReady()')
    logic += method(axis, 'const char *ecmcAxisBase::getHwNotReadyReason()')
    logic += method(plc_mc, 'inline double mc_get_startup_commands_held(')
    for name in ('mc_move_abs', 'mc_move_rel', 'mc_move_vel'):
        logic += method(plc_mc, 'inline double '+name+'(')

    logic += method(group, 'bool ecmcAxisGroup::getStartupReady() const')
    logic += method(group, 'int ecmcAxisGroup::getStartupBlockingAxis() const')
    logic += method(master_slave, 'bool ecmcMasterSlaveStateMachine::getStartupReady() const')
    logic += method(master_slave, 'int ecmcMasterSlaveStateMachine::getStartupBlockingAxis() const')
    logic += method(master_slave, 'bool ecmcMasterSlaveStateMachine::isMasterAxis(int axisIndex) const')
    cpp.write_text(stubs + logic + guards + '\nvoid tick() {\n' + release + producers + '\n}\n' + tests)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-I'+str(root/'main'), '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Startup execution gate: producers, command rejection, restore handshake, PLC readiness, and hardware error messages passed.')
