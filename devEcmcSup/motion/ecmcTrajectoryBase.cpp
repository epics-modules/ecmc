/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcTrajectoryBase.cpp
*
*  Created on: Nov 26, 2021
*      Author: anderssandstrom
*
\*************************************************************************/

#include "ecmcTrajectoryBase.h"
#include "ecmcErrorsList.h"
#include "ecmcRtLogger.h"
#include <stdio.h>

#define ecmcRtLoggerLogInfo(...) \
  ECMC_RT_LOG_AXIS_TRAJ_INFO((data_ ? data_->status_.axisId : -1), __VA_ARGS__)
#define ecmcRtLoggerLogError(...) \
  ECMC_RT_LOG_AXIS_TRAJ_ERROR((data_ ? data_->status_.axisId : -1), __VA_ARGS__)

ecmcTrajectoryBase::ecmcTrajectoryBase(ecmcAxisData &axisData,
                                       double        sampleTime)
  : ecmcError(&(axisData.status_.errorCode),
              &(axisData.status_.warningCode)) {
  data_ = &axisData;
  setExternalPtrs(&(data_->status_.errorCode), &(data_->status_.warningCode));
  initVars();
  sampleTime_ = sampleTime;
  invSampleTime_ = sampleTime > 0 ? 1.0 / sampleTime : 0.0;
}

ecmcTrajectoryBase::~ecmcTrajectoryBase() {}

void ecmcTrajectoryBase::initVars() {
  errorReset();
  distToStop_                  = 0;
  targetVelocity_              = 0;
  targetAcceleration_          = 0;
  targetDeceleration_          = 0;
  targetDecelerationEmerg_     = 0;
  targetJerk_                  = 0;
  sampleTime_                  = 1;
  invSampleTime_               = 1;
  posSetMinus1_                = 0;
  targetPosition_              = 0;
  currentPositionSetpoint_     = 0;
  currentVelocitySetpoint_     = 0;
  currentAccelerationSetpoint_ = 0;
  index_                       = 0;
  execute_                     = 0;
  executeOld_                  = 0;
  startPosition_               = 0;
  externalVeloLimit_           = 0;
  externalVeloLimitActive_     = 0;
  enable_                      = false;
  enableOld_                   = false;
  busy_                        = false;
  motionMode_                  = ECMC_MOVE_MODE_POS;
  latchedStopMode_             = ECMC_STOP_MODE_RUN;
}

double ecmcTrajectoryBase::getCurrentPosSet() {
  return currentPositionSetpoint_;
}

bool ecmcTrajectoryBase::getBusy() {
  return busy_;
}

int ecmcTrajectoryBase::getIndex() {
  return index_;
}

double ecmcTrajectoryBase::getNextVel() {
  return currentVelocitySetpoint_;
}

double ecmcTrajectoryBase::getCurrentAcc() {
  return currentAccelerationSetpoint_;
}

double ecmcTrajectoryBase::getTargetVel() {
  return targetVelocity_;
}

double ecmcTrajectoryBase::getAcc() {
  return targetAcceleration_;
}

double ecmcTrajectoryBase::getDec() {
  return targetDeceleration_;
}

double ecmcTrajectoryBase::getEmergDec() {
  return targetDecelerationEmerg_;
}

double ecmcTrajectoryBase::getJerk() {
  return targetJerk_;
}

double ecmcTrajectoryBase::getTargetPos() {
  return targetPosition_;
}

bool ecmcTrajectoryBase::getExecute() {
  return execute_;
}

void ecmcTrajectoryBase::setEnable(bool enable) {  
  enableOld_               = enable_;
  enable_                  = enable;
  currentVelocitySetpoint_ = 0;

  if (!enableOld_ && enable_) {
    posSetMinus1_            = startPosition_;
    currentPositionSetpoint_ = startPosition_;
    currentVelocitySetpoint_ = 0;
    distToStop_              = 0;
  }

  if (!enable_) {
    busy_ = false;
    execute_ = false;
  }
}

bool ecmcTrajectoryBase::getEnable() {
  return enable_;
}

int ecmcTrajectoryBase::setExecute(bool execute) {
  executeOld_ = execute_;
  execute_    = execute;

  if (!enable_ && execute_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Trajectory not enabled (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_TRAJ_NOT_ENABLED);
    execute_                     = false;
    currentVelocitySetpoint_     = 0;
    currentAccelerationSetpoint_ = 0;
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_TRAJ_NOT_ENABLED);
  }

  if (!executeOld_ && execute_) {
    posSetMinus1_            = startPosition_;
    currentPositionSetpoint_ = startPosition_;

    if (!busy_) {
      posSetMinus1_            = currentPositionSetpoint_;
      currentVelocitySetpoint_ = 0;
    }
    initTraj();
    currentPositionSetpoint_              = startPosition_;
    busy_                                 = true; // Trigger new trajectory
    data_->interlocks_.noExecuteInterlock = false;
    data_->refreshInterlocks();
  }
  return 0;
}

void ecmcTrajectoryBase::initTraj() {
  // Default empty..
}

void ecmcTrajectoryBase::setStartPos(double pos) {
  startPosition_ = checkModuloPos(pos);
}

void ecmcTrajectoryBase::setMotionMode(motionMode mode) {
  motionMode_ = mode;
}

interlockTypes ecmcTrajectoryBase::getInterlockStatus() {
  return interlockStatus_;
}

double ecmcTrajectoryBase::getSampleTime() {
  return sampleTime_;
}

int ecmcTrajectoryBase::validate() {
  if (sampleTime_ <= 0) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Sample time out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_TRAJ_INVALID_SAMPLE_TIME);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_TRAJ_INVALID_SAMPLE_TIME);
  }

  if (data_->control_.moduloRange < 0) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Modulo factor out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_TRAJ_MOD_FACTOR_OUT_OF_RANGE);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_TRAJ_MOD_FACTOR_OUT_OF_RANGE);
  }

  return 0;
}

motionDirection ecmcTrajectoryBase::checkDirection(double oldPos,
                                                   double newPos) {
  double diff = newPos - oldPos;

  // No modulo or no overflow in modulo
  if ((data_->control_.moduloRange == 0) ||
      (std::abs(diff) <
       data_->control_.moduloRange * ECMC_OVER_UNDER_FLOW_FACTOR)) {
    if (newPos > oldPos) {
      return ECMC_DIR_FORWARD;
    } else if (newPos < oldPos) {
      return ECMC_DIR_BACKWARD;
    }
    return ECMC_DIR_STANDSTILL;
  }

  // Overflow in modulo
  if (diff > 0) {
    return ECMC_DIR_BACKWARD;
  } else if (diff < 0) {
    return ECMC_DIR_FORWARD;
  }

  return ECMC_DIR_STANDSTILL;
}

motionDirection ecmcTrajectoryBase::getCurrSetDir() {
  return targetVelocity_ > 0 ? ECMC_DIR_FORWARD : ECMC_DIR_BACKWARD;
}

/* Calculates distance between two points*/
double ecmcTrajectoryBase::dist(double from, double to) {
  return to - from;
}

/* Calculates distance between two points, takes modulo into account*/
double ecmcTrajectoryBase::distModulo(double          from,
                                      double          to,
                                      motionDirection direction) {
  // check if modulo enabled
  if (data_->control_.moduloRange == 0) {
    return dist(from, to);
  }

  // modulo
  switch (direction) {
  case ECMC_DIR_BACKWARD:

    if (from >= to) {
      return to - from;
    }
    return -from - (data_->control_.moduloRange - to);

    break;

  case ECMC_DIR_FORWARD:

    if (from <= to) {
      return to - from;
    }
    return to + (data_->control_.moduloRange - from);

    break;

  case ECMC_DIR_STANDSTILL:
    return 0;
  }
  return 0;
}

double ecmcTrajectoryBase::checkModuloPos(double pos) {
  const double range = data_->control_.moduloRange;
  if (range == 0) {
    return pos;
  }
  // fmod(x, y) is x for nonnegative x already below a positive y.
  // Retain the legacy path for boundaries, negative positions and NaNs.
  if (pos >= 0 && pos < range) {
    return pos;
  }
  if (pos >= 0) {
    return std::fmod(pos, range);
  }
  return std::fmod(pos, range) + range;
}

void ecmcTrajectoryBase::setCurrentPosSet(double posSet) {
  currentPositionSetpoint_     = posSet;
  posSetMinus1_                = posSet;
  currentVelocitySetpoint_     = 0;
  currentAccelerationSetpoint_ = 0;
}

void ecmcTrajectoryBase::setTargetPos(double pos) {
  double distFWD = 0;
  double distBWD = 0;

  index_ = 0;


  // Modulo motion
  if (data_->control_.moduloRange > 0) {
    // Do not allow on the fly change for modulo motion
    if (busy_) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Setpoint change while busy not allowed in modulo mode (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_TRAJ_MOD_POS_CHANGE_WHILE_BUSY_NOT_ALLOWED);
      setErrorID(__FILE__,
                 __FUNCTION__,
                 __LINE__,
                 ERROR_TRAJ_MOD_POS_CHANGE_WHILE_BUSY_NOT_ALLOWED);
      return;
    }

    pos = checkModuloPos(pos);

    switch (data_->control_.moduloType) {
    case ECMC_MOD_MOTION_BWD:

      if (currentPositionSetpoint_ < pos) {
        pos = pos - data_->control_.moduloRange;
      }

      break;

    case ECMC_MOD_MOTION_FWD:

      if (currentPositionSetpoint_ > pos) {
        pos = pos + data_->control_.moduloRange;
      }

      break;

    case ECMC_MOD_MOTION_NORMAL:

      break;

    case ECMC_MOD_MOTION_CLOSEST:

      distFWD =
        std::abs(distModulo(currentPositionSetpoint_, pos, ECMC_DIR_FORWARD));
      distBWD =
        std::abs(distModulo(currentPositionSetpoint_, pos, ECMC_DIR_BACKWARD));

      if (distBWD < distFWD) {
        if (currentPositionSetpoint_ < pos) {
          pos = pos - data_->control_.moduloRange;
        }
      } else {
        if (currentPositionSetpoint_ > pos) {
          pos = pos + data_->control_.moduloRange;
        }
      }
      break;

    default:
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Modulo type out of range (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             ERROR_TRAJ_MOD_TYPE_OUT_OF_RANGE);
      setErrorID(__FILE__,
                 __FUNCTION__,
                 __LINE__,
                 ERROR_TRAJ_MOD_TYPE_OUT_OF_RANGE);
      break;
    }
  }
  targetPosition_ = pos;
  setTargetPosLocal(pos);
}

void ecmcTrajectoryBase::setTargetVel(double velTarget) {

  targetVelocity_ = velTarget;

  if(externalVeloLimitActive_) {
    if(std::abs(targetVelocity_)>std::abs(externalVeloLimit_)){
      // Limit positive
      if(targetVelocity_ > 0) {
        targetVelocity_ = std::abs(externalVeloLimit_);
      } else if(targetVelocity_ < 0) {
        // Limit negative
        targetVelocity_ = -std::abs(externalVeloLimit_);
      }
    }
  }
  
  initTraj();
}

void ecmcTrajectoryBase::setAcc(double acc) {
  targetAcceleration_ = acc;
  initTraj();
}

void ecmcTrajectoryBase::setEmergDec(double dec) {
  targetDecelerationEmerg_ = dec;
  initTraj();
}

void ecmcTrajectoryBase::setDec(double dec) {
  targetDeceleration_ = dec;

  if (targetDecelerationEmerg_ == 0) {
    targetDecelerationEmerg_ = targetDeceleration_ * 3;
  }
  initTraj();
}

// Not used
void ecmcTrajectoryBase::setJerk(double jerk) {
  targetJerk_ = jerk;
  initTraj();
}

int ecmcTrajectoryBase::initStopRamp(double currentPos,
                                     double currentVel,
                                     double currentAcc) {
  enable_                  = true;
  busy_                    = true;
  currentPositionSetpoint_ = currentPos;
  currentVelocitySetpoint_ = currentVel;
  return 0;
}

double ecmcTrajectoryBase::getNextPosSet() {
  // "Main" of trajectory generator. Needs to be called exactly once per cycle.
  // Updates trajectory setpoint

  // Some error occured. Axis lost enable.. abort
  if (busy_ && !data_->status_.statusWord_.enabled) {
    double tempPos = getCurrentPosSet();
    busy_ = false;
    updateSetpoint(tempPos, 0, 0, busy_);
  }

  if (!busy_ || !enable_) {
    if (execute_ && !enable_) {
      setErrorID(__FILE__,
                 __FUNCTION__,
                 __LINE__,
                 ERROR_TRAJ_EXECUTE_BUT_NO_ENABLE);
    }
    double tempPos = getCurrentPosSet();
    updateSetpoint(tempPos, 0, 0, busy_);

    // setCurrentPosSet(tempPos);
    return tempPos;
  }

  index_++;

  if (!execute_ && (data_->status_.statusWord_.trajsource == ECMC_DATA_SOURCE_INTERNAL)) {
    data_->interlocks_.noExecuteInterlock = true;    
    data_->refreshInterlocks();
  }

  double nextSetpoint     = currentPositionSetpoint_;
  double nextVelocity     = currentVelocitySetpoint_;
  double nextAcceleration = currentAccelerationSetpoint_;

  // Execute derived class traj generator
  nextSetpoint = internalTraj(&nextVelocity, &nextAcceleration, &busy_);

  return updateSetpoint(nextSetpoint, nextVelocity, nextAcceleration, busy_);
}

double ecmcTrajectoryBase::updateSetpoint(double nextSetpoint,
                                          double nextVelocity,
                                          double nextAcceleration,
                                          bool   busy) {
  posSetMinus1_                = currentPositionSetpoint_;
  currentPositionSetpoint_     = checkModuloPos(nextSetpoint);
  currentVelocitySetpoint_     = nextVelocity;
  currentAccelerationSetpoint_ = nextAcceleration;
  busy_                        = busy;
  distToStop_                  = distToStop(currentVelocitySetpoint_);

  // In velocity mode always update taregetposition
  if (motionMode_ == ECMC_MOVE_MODE_VEL) {
    targetPosition_ = currentPositionSetpoint_;
  }
  return currentPositionSetpoint_;
}

double ecmcTrajectoryBase::getTargetPosMod() {
  return checkModuloPos(targetPosition_);
}

// Set velo limit from external source (like ecmc_plugin_safety)
void ecmcTrajectoryBase::setExternalMaxVelo(double veloLimit,int active) {
  externalVeloLimit_       = veloLimit;
  externalVeloLimitActive_ = active;
}
