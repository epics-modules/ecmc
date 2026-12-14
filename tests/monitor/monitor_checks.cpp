// Direct monitor samples isolate timing from trajectory/plant behavior.
// Existing virtual-axis suites cover the surrounding motion integration.
// Basis labels and unresolved decisions: ../EXPECTATIONS.md, Monitor (M1-M4).
#include "ecmcMonitor.h"
#include "ecmcErrorsList.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
extern std::vector<std::string> monitorErrorMessages;

static std::string context;
static size_t scenarios = 0, samples = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error( \
  context + ": line " + std::to_string(__LINE__) + ": " #condition); } while (0)

struct Bench {
  ecmcAxisData data;
  std::array<ecmcEncoder *, ECMC_MAX_ENCODERS> encoders{};
  std::unique_ptr<ecmcMonitor> monitor;
  Bench() {
    ++scenarios;
    data.status_.sampleTime = 0.001;
    data.status_.axisId = 1;
    data.status_.command = ECMC_CMD_MOVEABS;
    data.control_.command = ECMC_CMD_MOVEABS;
    data.status_.statusWord_.instartup = false;
    monitor = std::make_unique<ecmcMonitor>(data, encoders.data());
    monitor->setLimitSwitchBwdPLCOverride(true);
    monitor->setLimitSwitchFwdPLCOverride(true);
    monitor->setLimitSwitchBwdPLCOverrideValue(true);
    monitor->setLimitSwitchFwdPLCOverrideValue(true);
    monitor->setEnableAtTargetMon(false);
    monitor->setEnableLagMon(false);
    monitor->setEnableStallMon(false);
    monitor->setEnableCheckEncsDiff(false);
    monitor->setEnable(true);
    CHECK(monitor->validate() == 0);
  }
  void tick(bool enabled = true, bool request = true) {
    ++samples;
    data.control_.controlWord_.enableCmd = request;
    data.status_.statusWord_.enable = request;
    data.status_.statusWord_.enabled = enabled;
    monitor->readEntries();
    monitor->execute();
    data.statusOld_ = data.status_;
  }
  void settle() { tick(); tick(); }
};

static void followingError() {
  // DOC: ecmcMotion.h::setAxisMonPosLagTol/Time describes excessive error.
  // COMPAT/REVIEW M1: exact N+1 trajectory / 2N drive sample counts are
  // implementation conventions, not an independently confirmed timing spec.
  for (int delay : {0, 1, 2, 5}) for (double sign : {-1., 1.}) {
    context = "lag threshold/time delay=" + std::to_string(delay);
    Bench b;
    CHECK(b.monitor->setPosLagTol(0.5) == 0);
    CHECK(b.monitor->setPosLagTime(delay) == 0);
    b.monitor->setEnableLagMon(true);
    b.settle();
    // DOC: the API says "exceeds" the tolerance; equality does not exceed it.
    b.data.status_.cntrlError = sign * 0.5;
    for (int i = 0; i < 8; ++i) {
      b.tick();
      CHECK(!b.data.interlocks_.lagTrajInterlock && !b.data.interlocks_.lagDriveInterlock);
    }
    b.data.status_.cntrlError = sign * 0.6;
    for (int i = 1; i <= 2 * delay + 5; ++i) {
      b.tick();
      CHECK(b.data.interlocks_.lagTrajInterlock == (i > delay));
      CHECK(b.data.interlocks_.lagDriveInterlock == (i >= 2 * delay));
    }
    CHECK(b.monitor->getErrorID() == ERROR_MON_MAX_POSITION_LAG_EXCEEDED);
    b.data.status_.cntrlError = 0;
    b.tick();
    CHECK(!b.data.interlocks_.lagTrajInterlock && !b.data.interlocks_.lagDriveInterlock);
    CHECK(b.monitor->getErrorID() == ERROR_MON_MAX_POSITION_LAG_EXCEEDED);
    b.monitor->errorReset(); b.tick();
    CHECK(b.monitor->getErrorID() == 0 && !b.data.interlocks_.axisErrorStateInterlock);
  }
  for (int interruption = 0; interruption < 4; ++interruption) {
    // COMPAT: countdown rearming, enabled-history guard and error-reset policy.
    context = "lag interrupted counter mode=" + std::to_string(interruption);
    Bench b;
    b.monitor->setPosLagTol(0.5); b.monitor->setPosLagTime(3);
    b.monitor->setEnableLagMon(true); b.settle();
    b.data.status_.cntrlError = 1;
    b.tick(); b.tick(); b.tick();
    CHECK(!b.data.interlocks_.lagTrajInterlock);
    if (interruption == 0) { b.data.status_.cntrlError = 0; b.tick(); }
    if (interruption == 1) { b.tick(false); b.tick(); }
    if (interruption == 2) b.tick(true, false);
    if (interruption == 3) {
      b.monitor->setEnableLagMon(false); b.tick(); b.monitor->setEnableLagMon(true);
    }
    b.data.status_.cntrlError = 1;
    for (int i = 0; i < 3; ++i) { b.tick(); CHECK(!b.data.interlocks_.lagTrajInterlock); }
    b.tick(); CHECK(b.data.interlocks_.lagTrajInterlock);
    b.monitor->errorReset();
    for (int i = 0; i < 3; ++i) { b.tick(); CHECK(!b.data.interlocks_.lagTrajInterlock); }
    b.tick(); CHECK(b.data.interlocks_.lagTrajInterlock);
  }
}

static void followingErrorTripDiagnostics() {
  context = "following error logs the trip sample once per episode";
  Bench b;
  b.monitor->setPosLagTol(.02); b.monitor->setPosLagTime(100);
  b.monitor->setEnableLagMon(true); b.settle();
  monitorErrorMessages.clear();
  b.data.status_.currentPositionSetpoint = 1.125;
  b.data.status_.currentPositionActual = 1.1;
  b.data.status_.currentVelocitySetpoint = -1;
  b.data.status_.cntrlOutput = -.95;
  b.data.control_.primaryEncIndex = 1;
  b.data.status_.cntrlError = .025;
  for (int i=0; i<100; ++i) b.tick();
  CHECK(monitorErrorMessages.empty());
  b.tick();
  CHECK(monitorErrorMessages.size()==1);
  const std::string trip = monitorErrorMessages.front();
  for (const char *field : {"following-error trip", "err=0.025", "tol=0.02",
                           "cycles=101/100", "set=1.125", "act=1.1",
                           "vel=-1", "out=-0.95", "enc=2"}) {
    CHECK(trip.find(field)!=std::string::npos);
  }
  for (int i=0; i<300; ++i) b.tick();
  CHECK(monitorErrorMessages.size()==1);
  b.data.status_.cntrlError=0; b.tick(); b.monitor->errorReset();
  b.data.status_.cntrlError=-.03;
  for (int i=0; i<101; ++i) b.tick();
  CHECK(monitorErrorMessages.size()==2);
  CHECK(monitorErrorMessages.back().find("err=-0.03")!=std::string::npos);
}

static void maximumVelocity() {
  // DOC: ecmcMotion.h::setAxisMonMaxVel/EnableMaxVel: either velocity may
  // exceed the limit, and monitoring must be enabled. Sign symmetry is INFERRED.
  for (int trajDelay : {0, 1, 3}) for (int driveDelay : {0, 1, 3})
    for (bool actual : {false, true}) for (double sign : {-1., 1.}) {
      context = "max velocity trajectory=" + std::to_string(trajDelay) +
                " drive=" + std::to_string(driveDelay);
      Bench b;
      b.monitor->setMaxVel(2);
      b.monitor->setMaxVelTrajTime(trajDelay);
      b.monitor->setMaxVelDriveTime(driveDelay);
      b.monitor->setEnableMaxVelMon(true);
      b.settle();
      auto &velocity = actual ? b.data.status_.currentVelocityActual :
                                b.data.status_.currentVelocitySetpoint;
      velocity = sign * 2;
      for (int i = 0; i < 5; ++i) {
        b.tick();
        CHECK(!b.data.interlocks_.maxVelocityTrajInterlock);
        CHECK(!b.data.interlocks_.maxVelocityDriveInterlock);
      }
      velocity = sign * 2.1;
      // COMPAT/REVIEW M2: exact boundary and cumulative delay convention.
      const int trajTrip = std::max(1, trajDelay);
      const int driveTrip = trajTrip + std::max(1, driveDelay) - 1;
      for (int i = 1; i <= driveTrip + 8; ++i) {
        b.tick();
        CHECK(b.data.interlocks_.maxVelocityTrajInterlock == (i >= trajTrip));
        // INFERRED: once tripped, the drive flag must not periodically flicker
        // while the trajectory trip remains latched. Clearing policy is M2.
        CHECK(b.data.interlocks_.maxVelocityDriveInterlock == (i >= driveTrip));
      }
      CHECK(b.monitor->getErrorID() == ERROR_MON_MAX_VELOCITY_EXCEEDED);
      // COMPAT/REVIEW M2: recovery of speed alone does not clear this latch.
      velocity = 0;
      for (int i = 0; i < 8; ++i) {
        b.tick(); CHECK(b.data.interlocks_.maxVelocityDriveInterlock);
      }
      b.monitor->errorReset(); b.tick();
      CHECK(b.monitor->getErrorID() == 0);
      CHECK(!b.data.interlocks_.maxVelocityTrajInterlock);
    }
  for (int mode = 0; mode < 4; ++mode) {
    // DOC: disabled monitor does not trip. COMPAT/REVIEW M2: the tested
    // disable/feedback/reset clearing rules are separate policy expectations.
    context = "overspeed disable/reset mode=" + std::to_string(mode);
    Bench b;
    b.monitor->setMaxVel(2); b.monitor->setMaxVelTrajTime(0);
    b.monitor->setMaxVelDriveTime(0);
    // A disabled monitor must never trip, including zero configured delays.
    b.data.status_.currentVelocityActual = 3;
    b.settle();
    CHECK(!b.data.interlocks_.maxVelocityTrajInterlock);
    b.monitor->setEnableMaxVelMon(true);
    b.tick(); CHECK(b.data.interlocks_.maxVelocityDriveInterlock);
    if (mode == 0) b.monitor->setEnableMaxVelMon(false);
    if (mode == 1) { b.tick(false); }
    if (mode == 2) { b.tick(true, false); }
    if (mode == 3) {
      b.data.status_.currentVelocityActual = 0;
      b.monitor->errorReset();
    }
    if (mode == 0 || mode == 3) b.tick();
    CHECK(!b.data.interlocks_.maxVelocityTrajInterlock);
    CHECK(!b.data.interlocks_.maxVelocityDriveInterlock);
  }
}

static void targetDetection() {
  // DOC: ecmcMotion.h::setAxisMonAtTargetTol/Time requires sustained proximity.
  // COMPAT/REVIEW M3: strict < tolerance, N+1 samples and busy suppression.
  for (int delay : {0, 1, 4}) {
    context = "at-target consecutive samples delay=" + std::to_string(delay);
    Bench b;
    b.monitor->setAtTargetTol(0.5); b.monitor->setAtTargetTime(delay);
    b.monitor->setEnableAtTargetMon(true);
    b.data.status_.cntrlError = 0.5;
    for (int i = 0; i < delay + 3; ++i) { b.tick(); CHECK(!b.monitor->getAtTarget()); }
    b.data.status_.cntrlError = 0.4;
    for (int i = 1; i <= delay + 2; ++i) {
      b.tick(); CHECK(b.monitor->getAtTarget() == (i > delay));
    }
    b.data.status_.cntrlError = 0.5; b.tick(); CHECK(!b.monitor->getAtTarget());
    b.data.status_.cntrlError = 0.4;
    for (int i = 0; i <= delay; ++i) b.tick();
    CHECK(b.monitor->getAtTarget());
    b.data.status_.statusWord_.localBusy = true;
    b.tick(); CHECK(!b.monitor->getAtTarget());
  }
}

// USER: encoder measurement noise can clear at-target without a lag fault.
// Match the slit profile: .01 mm target band, .02 mm lag band, 100 samples.
static void noisyTargetDetection() {
  context = "slit encoder noise and target recovery";
  Bench b;
  b.monitor->setAtTargetTol(.01); b.monitor->setAtTargetTime(100);
  b.monitor->setEnableAtTargetMon(true);
  b.monitor->setPosLagTol(.02); b.monitor->setPosLagTime(100);
  b.monitor->setEnableLagMon(true);
  b.settle();
  for (int i = 0; i < 1100; ++i) {
    b.data.status_.cntrlError = (i % 2 ? -.001 : .001);
    b.tick();
    if (i > 100) CHECK(b.monitor->getAtTarget());
    CHECK(b.monitor->getErrorID() == 0);
  }
  for (double disturbance : {-.014, .014}) {
    b.data.status_.cntrlError = disturbance;
    b.tick(); CHECK(!b.monitor->getAtTarget());
    CHECK(b.monitor->getErrorID() == 0);
    b.data.status_.cntrlError = 0;
    for (int i = 0; i < 100; ++i) {
      b.tick(); CHECK(!b.monitor->getAtTarget());
    }
    b.tick(); CHECK(b.monitor->getAtTarget());
    CHECK(b.monitor->getErrorID() == 0);
  }
}

static void directionalLimits() {
  // DOC: ecmcMotion.h::setAxisMonLatchLimit describes bounce retention.
  // COMPAT/REVIEW M4: clearing on moving-away feedback is not proof that a
  // new motion command may bypass the stop required by the public wording.
  for (bool fwd : {false, true}) for (bool latch : {false, true}) {
    context = "limit direction/latch fwd=" + std::to_string(fwd) + " latch=" + std::to_string(latch);
    Bench b; b.monitor->setLatchAtLimit(latch); b.settle();
    b.data.status_.statusWord_.moving = true;
    b.data.status_.currentVelocityActual = fwd ? 1 : -1;
    b.monitor->setLimitSwitchFwdPLCOverrideValue(!fwd);
    b.monitor->setLimitSwitchBwdPLCOverrideValue(fwd);
    b.tick();
    CHECK(b.data.interlocks_.fwdLimitInterlock == fwd);
    CHECK(b.data.interlocks_.bwdLimitInterlock == !fwd);
    CHECK(b.data.interlocks_.trajSummaryInterlockFWD == fwd);
    CHECK(b.data.interlocks_.trajSummaryInterlockBWD == !fwd);
    b.monitor->setLimitSwitchFwdPLCOverrideValue(true);
    b.monitor->setLimitSwitchBwdPLCOverrideValue(true);
    b.tick();
    CHECK((fwd ? b.data.interlocks_.fwdLimitInterlock : b.data.interlocks_.bwdLimitInterlock) == latch);
    // COMPAT/REVIEW M4: moving remains true here; no command is submitted.
    b.data.status_.currentVelocityActual *= -1;
    b.tick();
    CHECK(!b.data.interlocks_.fwdLimitInterlock && !b.data.interlocks_.bwdLimitInterlock);
    b.monitor->errorReset(); b.tick(); CHECK(b.monitor->getErrorID() == 0);
  }
  for (bool stopAtAny : {false, true}) {
    // COMPAT: exact both-limits fault and summary mapping.
    context = "both limits/stop at any limit";
    Bench b; b.monitor->setStopAtAnyLimit(stopAtAny); b.settle();
    b.monitor->setLimitSwitchFwdPLCOverrideValue(false);
    b.monitor->setLimitSwitchBwdPLCOverrideValue(stopAtAny);
    b.tick();
    CHECK(b.data.interlocks_.bothLimitsLowInterlock);
    CHECK(b.monitor->getErrorID() == ERROR_MON_BOTH_LIMIT_INTERLOCK);
    CHECK(b.data.interlocks_.driveSummaryInterlock);
    b.monitor->setLimitSwitchFwdPLCOverrideValue(true);
    b.monitor->setLimitSwitchBwdPLCOverrideValue(true);
    b.monitor->errorReset(); b.tick();
    CHECK(!b.data.interlocks_.driveSummaryInterlock && b.monitor->getErrorID() == 0);
  }
  for (auto type : {ECMC_PLC_INTERLOCK_DIR_BOTH, ECMC_PLC_INTERLOCK_DIR_BWD, ECMC_PLC_INTERLOCK_DIR_FWD}) {
    // INFERRED: direction names describe which trajectory direction to block.
    context = "PLC directional interlock";
    Bench b; b.settle();
    b.monitor->setPLCInterlock(true, type); b.tick();
    CHECK(b.data.interlocks_.trajSummaryInterlockFWD == (type != ECMC_PLC_INTERLOCK_DIR_BWD));
    CHECK(b.data.interlocks_.trajSummaryInterlockBWD == (type != ECMC_PLC_INTERLOCK_DIR_FWD));
    b.monitor->setPLCInterlock(false, type); b.tick();
    CHECK(!b.data.interlocks_.trajSummaryInterlockFWD && !b.data.interlocks_.trajSummaryInterlockBWD);
  }
}

// USER: one-sample flicker must preserve direction-specific latch policy.
// PLC overrides isolate monitor behavior; this does not test input filtering.
static void bouncingLimits() {
  for (bool forward : {false, true}) for (bool latch : {false, true}) {
    context = "bouncing directional limit";
    Bench b;
    b.monitor->setLatchAtLimit(latch);
    b.settle();
    b.data.status_.statusWord_.moving = true;
    b.data.status_.currentVelocityActual = forward ? 1 : -1;
    for (bool ok : {false, true, false, true, false, true}) {
      if (forward) b.monitor->setLimitSwitchFwdPLCOverrideValue(ok);
      else b.monitor->setLimitSwitchBwdPLCOverrideValue(ok);
      b.tick();
      const bool blocked = !ok || latch;
      CHECK(b.data.interlocks_.trajSummaryInterlockFWD == (forward && blocked));
      CHECK(b.data.interlocks_.trajSummaryInterlockBWD == (!forward && blocked));
      CHECK(b.monitor->getErrorID() == 0);
    }
    b.data.status_.statusWord_.moving = false;
    b.data.status_.currentVelocityActual = 0;
    b.tick();
    CHECK(!b.data.interlocks_.trajSummaryInterlockFWD);
    CHECK(!b.data.interlocks_.trajSummaryInterlockBWD);
  }
}

// INFERRED common-data contract; real monitor and encoder input processing.
static void commonDataInputs() {
  context = "common data inputs";
  Bench bench;
  double limit = 1;
  int healthy = 1;
  ecmcDataItem limitItem("static.limit");
  limitItem.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&limit), sizeof(limit));
  limitItem.setEcmcDataType(ECMC_EC_F64);
  limitItem.setAllowWriteToEcmc(false);
  ecmcDataAccess limitAccess;
  CHECK(ecmcDataAccess::bind(limitItem, &healthy, true, &limitAccess));
  CHECK(bench.monitor->setDataAtIndex(limitAccess, ECMC_MON_ENTRY_INDEX_LOWLIM, -1) == 0);
  bench.monitor->setLimitSwitchBwdPLCOverride(false);
  bench.monitor->readEntries();
  CHECK(bench.data.status_.statusWord_.limitbwd);
  limit = 0;
  bench.monitor->readEntries();
  CHECK(!bench.data.status_.statusWord_.limitbwd);
  healthy = 0; limit = 1;
  bench.monitor->readEntries();
  CHECK(!bench.data.status_.statusWord_.limitbwd); // Preserve last valid input.
  CHECK(bench.monitor->getErrorID() == ERROR_EC_ENTRY_EC_DOMAIN_ERROR);
  healthy = 1;
  bench.monitor->errorReset();
  bench.monitor->readEntries();
  CHECK(bench.data.status_.statusWord_.limitbwd);

  ecmcAxisData axis;
  axis.status_.sampleTime = 0.001;
  axis.status_.axisId = 2;
  axis.status_.statusWord_.encsource = ECMC_DATA_SOURCE_INTERNAL;
  ecmcAsynPortDriver port;
  ecmcEncoder encoder(&port, axis, 0.001, 1);
  double position = 10.5;
  ecmcDataItem positionItem("global.position");
  positionItem.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&position), sizeof(position));
  positionItem.setEcmcDataType(ECMC_EC_F64);
  positionItem.setAllowWriteToEcmc(false);
  ecmcDataAccess positionAccess;
  CHECK(ecmcDataAccess::bind(positionItem, &healthy, false, &positionAccess));
  CHECK(encoder.setDataAtIndex(positionAccess, ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION, -1) == 0);
  CHECK(encoder.setScaleNum(2) == 0);
  CHECK(encoder.setScaleDenom(1) == 0);
  CHECK(encoder.setPosFilterEnable(false) == 0);
  CHECK(encoder.validate() == 0);
  encoder.readEntries(true);
  CHECK(encoder.getRawPosRegisterDouble() == 10.5);
  position = 13.25;
  encoder.readEntries(true);
  CHECK(encoder.getRawPosRegisterDouble() == 13.25);
  const double lastPosition = encoder.getActPos();
  healthy = 0; position = 99;
  encoder.readEntries(true);
  CHECK(encoder.getRawPosRegisterDouble() == 13.25);
  CHECK(encoder.getActPos() == lastPosition);
  healthy = 1;
  encoder.errorReset();
  encoder.readEntries(true);
  CHECK(encoder.getRawPosRegisterDouble() == 99);
}

// USER: cross the native 16-bit boundary in both directions with continuous
// reconstructed position. Raw counts are an independent integer reference.
static void encoderWraparound() {
  context = "16-bit incremental encoder wraparound";
  ++scenarios;
  ecmcAxisData data;
  data.status_.sampleTime = .001;
  data.status_.axisId = 1;
  data.status_.statusWord_.encsource = ECMC_DATA_SOURCE_INTERNAL;
  ecmcAsynPortDriver port;
  ecmcEncoder encoder(&port, data, .001, 1);
  uint16_t raw = 0;
  int healthy = 1;
  ecmcDataItem item("test.rawCounter");
  item.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&raw), sizeof(raw));
  item.setEcmcDataType(ECMC_EC_U16);
  item.setAllowWriteToEcmc(false);
  ecmcDataAccess access;
  CHECK(ecmcDataAccess::bind(item, &healthy, false, &access));
  CHECK(encoder.setDataAtIndex(access, ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION, -1) == 0);
  CHECK(encoder.setBits(16) == 0);
  CHECK(encoder.setType(ECMC_ENCODER_TYPE_INCREMENTAL) == 0);
  CHECK(encoder.setScaleNum(1) == 0);
  CHECK(encoder.setScaleDenom(12800) == 0);
  CHECK(encoder.setPosFilterEnable(false) == 0);
  CHECK(encoder.validate() == 0);
  encoder.readEntries(true);
  encoder.setActPos(0);
  int count = 0;
  for (int target : {2000, -2000, 2000, 0}) {
    const int direction = target > count ? 1 : -1;
    while (count != target) {
      count += direction;
      raw = static_cast<uint16_t>(count);
      encoder.readEntries(true);
      ++samples;
      CHECK(encoder.getErrorID() == 0);
      CHECK(std::abs(encoder.getActPos() - count / 12800.0) < 1e-10);
    }
  }
}

extern int monitorWarnings;
static void sharedLimitInputs() {
  context = "duplicate hard limit warning";
  Bench b;
  uint32_t value = 3;
  int healthy = 1;
  ecmcDataItem item("limitWord");
  item.setEcmcDataPointer(reinterpret_cast<uint8_t *>(&value), sizeof(value));
  item.setEcmcDataType(ECMC_EC_U32);
  item.setAllowWriteToEcmc(false);
  ecmcDataAccess access;
  CHECK(ecmcDataAccess::bind(item, &healthy, 0, &access));
  b.monitor->setLimitSwitchBwdPLCOverride(false);
  b.monitor->setLimitSwitchFwdPLCOverride(false);
  for (int mode = 0; mode < 5; ++mode) {
    access.simulatedConstant = mode == 2;
    b.monitor->setLimitSwitchFwdPLCOverride(mode >= 3);
    b.monitor->setLimitSwitchBwdPLCOverride(mode == 4);
    CHECK(b.monitor->setDataAtIndex(access, ECMC_MON_ENTRY_INDEX_LOWLIM, 0) == 0);
    CHECK(b.monitor->setDataAtIndex(access, ECMC_MON_ENTRY_INDEX_HIGHLIM, mode == 1 ? 1 : 0) == 0);
    const int before = monitorWarnings;
    CHECK(b.monitor->validate() == 0);
    CHECK(monitorWarnings == before + (mode == 0));
  }
}

int main() {
  try {
    sharedLimitInputs(); followingError(); followingErrorTripDiagnostics(); maximumVelocity(); targetDetection(); noisyTargetDetection(); directionalLimits(); bouncingLimits(); commonDataInputs(); encoderWraparound();
    std::cout << "Monitor: " << scenarios << " scenarios, " << samples << " production samples passed.\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
