/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcEncoder.cpp
*
*  Created on: Mar 14, 2016
*      Author: anderssandstrom
*
\*************************************************************************/

#include "ecmcEncoder.h"
#include "ecmcAsynPortDriver.h"
#include "ecmcRtLogger.h"
#include <algorithm>
#include <cstring>
#include <cmath>

namespace {
asynStatus asynWriteEncoderControl(void *data,
                                     size_t bytes,
                                     asynParamType asynParType,
                                     void *userObj) {
  if (!userObj) {
    return asynError;
  }
  return static_cast<ecmcEncoder*>(userObj)->
         encoderAsynWriteControl(data, bytes, asynParType);
}
}

#define ecmcRtLoggerLogInfo(...) \
  ECMC_RT_LOG_AXIS_ENC_INFO((data_ ? data_->status_.axisId : -1), __VA_ARGS__)
#define ecmcRtLoggerLogError(...) \
  ECMC_RT_LOG_AXIS_ENC_ERROR((data_ ? data_->status_.axisId : -1), __VA_ARGS__)

ecmcEncoder::ecmcEncoder(ecmcAsynPortDriver *asynPortDriver,
                         ecmcAxisData       &axisData,
                         double              sampleTime,
                         int                 index)
  : ecmcDataLink(&(axisData.status_.errorCode),
                    &(axisData.status_.warningCode)) {
  initVars();
  asynPortDriver_ = asynPortDriver;
  data_           = &axisData;
  setExternalPtrs(&(data_->status_.errorCode), &(data_->status_.warningCode));
  // Clear error state after external pointers are valid to avoid null deref in reset
  errorReset();
  sampleTimeMs_ = sampleTime * 1000;
  invSampleTime_ = sampleTime > 0 ? 1.0 / sampleTime : 0.0;
  delayTimeS_ = 2 * sampleTime;  // 2 cycles delay as default
  

  // Encoder index start from 1 here, to get asyn param naming correct
  index_ = index;
  int errorCode = initAsyn();
  if (errorCode) {
    setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }

  velocityFilter_ = new ecmcFilter(sampleTime, ECMC_FILTER_VELO_DEF_SIZE);
  positionFilter_ = new ecmcFilter(sampleTime, ECMC_FILTER_POS_DEF_SIZE);

  if (!velocityFilter_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Failed to allocate velocity-filter object.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    setErrorID(__FILE__, __FUNCTION__, __LINE__,
               ERROR_ENC_VELOCITY_FILTER_NULL);
    delete positionFilter_;
    positionFilter_ = NULL;
    return;
  }
  refreshDelayCompensationConstants();
}

ecmcEncoder::~ecmcEncoder() {
  if (powerEnabled_) --data_->powerEnabledEncoderCount_;
  delete velocityFilter_;
  velocityFilter_ = NULL;

  delete positionFilter_;
  positionFilter_ = NULL;

  delete lookupTable_;
}

void ecmcEncoder::initVars() {
  index_                  = 0;
  encType_                = ECMC_ENCODER_TYPE_INCREMENTAL;
  rawPosMultiTurn_        = 0;
  rawRange_               = 0;
  rawLimit_               = 0;
  rawAbsLimit_            = 0;
  bits_                   = 0;
  rawPosDoubleOld_        = 0;
  rawPosDouble_           = 0;
  rawPosUintOld_          = 0;
  rawPosUint_             = 0;
  scale_                  = 0;
  invScale_               = 0;
  delayCompAbsScale_       = 0;
  delayCompMinTrustedVel_  = 0;
  delayCompMaxDistance_    = 0;
  engOffset_              = 0;
  actPos_                 = 0;
  actPosUncompensated_    = 0;
  actPosOld_              = 0;
  actPosDelayBaseOld_     = 0;
  sampleTimeMs_           = 1;
  invSampleTime_          = 0;
  actVel_                 = 0;
  actPosLocal_            = 0;
  actVelLocal_            = 0;
  homed_                  = false;
  enablePositionFilter_   = false;
  enableVelocityFilter_   = true;
  scaleNum_               = 0;
  scaleDenom_             = 1;
  absBits_                = 0;
  totalRawMask_           = ECMC_ENCODER_MAX_VALUE_64_BIT;
  totalRawRegShift_       = 0;
  rawPosOffset_           = 0;
  encLatchFunctEnabled_   = 0;
  encLatchStatus_         = 0;
  encLatchStatusOld_      = 0;
  rawEncLatchPos_         = 0;
  rawTurns_               = 0;
  rawTurnsOld_            = 0;
  actEncLatchPos_         = 0;
  rawAbsPosDouble_        = 0;
  rawAbsPosDoubleOld_     = 0;
  rawAbsPosUint_          = 0;
  rawAbsPosUintOld_       = 0;
  hwReset_                = 0;
  hwErrorAlarm0_          = 0;
  hwErrorAlarm0Old_       = 0;
  hwErrorAlarm1_          = 0;
  hwErrorAlarm1Old_       = 0;
  hwErrorAlarm2_          = 0;
  hwErrorAlarm2Old_       = 0;
  hwWarning_              = 0;
  hwWarningOld_           = false;
  hwResetDefined_         = false;
  hwErrorAlarm0Defined_   = false;
  hwErrorAlarm1Defined_   = false;
  hwErrorAlarm2Defined_   = false;
  hwWarningDefined_       = false;
  hwReadyBitDefined_      = false;
  masterOKOld_            = false;
  hwActPosDefined_        = false;
  refEncIndex_            = -1;
  refDuringHoming_        = true;
  homeLatchCountOffset_   = 0;
  encPosAct_              = NULL;
  encVelAct_              = NULL;
  asynPortDriver_         = NULL;
  encErrId_               = NULL;
  maxPosDiffToPrimEnc_    = 0;
  encInitilized_          = 0;
  hwReady_                = 0;
  hwReadyOld_             = 0;
  hwReadyInvert_          = 0;
  powerEnabled_ = false;
  powerRequested_ = false;
  powerOn_ = false;
  powerActiveHigh_ = true;
  powerPositionSync_ = false;
  powerFirstSample_ = false;
  powerState_ = 0;
  statusWord_ = 0;
  statusWordOld_ = UINT32_MAX;
  powerError_ = 0;
  powerReadyCycles_ = 0;
  powerDelayS_ = 0.1;
  powerTimeoutS_ = 5;
  powerElapsedS_ = 0;
  powerOffDelayS_ = 2;
  powerIdleElapsedS_ = 0;
  powerIdleOff_ = false;
  statusWordParam_ = nullptr;
  powerControl_ = 0;
  powerReleasePending_ = false;
  hwSumAlarmOld_          = false;
  hwSumAlarm_             = false;
  homeParamsValid_        = 0;
  homeVelTowardsCam_      = 0;
  homeVelOffCam_          = 0;
  homePosition_           = 0;
  homeSeqId_              = 0;
  homeEnablePostMove_     = 0;
  homePostMoveTargetPos_  = 0;
  homeAcc_                = 0;
  homeDec_                = 0;
  hwTriggedHomingEnabled_ = false;
  domainOK_               = 0;
  encLocalErrorId_        = 0;
  encLocalErrorIdOld_     = 0;
  lookupTableEnable_      = 0;
  lookupTable_            = NULL;
  lookupTableRange_       = 0;
  enableDelayTime_        = false;
  delayCompStateValid_    = false;
  lookupTableScale_       = 1;
  encLatchArm_                   = 0;
  touchProbeAutoRearm_           = false;
  touchProbeRearmState_          = 0;
  encLatchControlEnabled_        = false;
  encLatchControlDisablePending_ = false;
  encLatchControlWordArm_        = 1;
  encLatchControlWordIdle_       = 0;
  encLatchControlBits_           = 1;  // default to write 1 bit to arm latch
  encLatchSequence_              = 0;
  encLatchTimestampRaw_          = 0;
  encLatchTimestampBits_         = 0;
  encLatchTimestampValid_        = false;
  touchProbeFunctEnabled_        = false;
  touchProbeStatus_              = false;
  touchProbeStatusOld_           = false;
  rawTouchProbePos_              = 0;
  rawTouchProbePosMultiTurn_     = 0;
  touchProbeControlWordArm_      = 1;
  touchProbeControlWordIdle_     = 0;
  touchProbeControlBits_         = 1;
  touchProbeControlEnabled_      = false;
  touchProbeControlDisablePending_ = false;
  touchProbeArm_                 = false;
  actTouchProbePos_              = 0;
  touchProbeSequence_            = 0;
  touchProbeTimestampRaw_        = 0;
  touchProbeTimestampBits_       = 0;
  touchProbeTimestampValid_      = false;
  touchProbeAsynParamsCreated_   = false;
  touchProbeAsynValid_           = 0;
  touchProbeAsynSequence_        = 0;
  touchProbeAsynPosition_        = 0;
  touchProbeAsynTimestampValid_  = 0;
  touchProbeAsynTimestampRaw_    = 0;
  touchProbeAsynEventTimeNs_     = 0;
  encoderControlWord_           = 0;
  touchProbeAsynValidParam_      = NULL;
  touchProbeAsynSequenceParam_   = NULL;
  touchProbeAsynPositionParam_   = NULL;
  touchProbeAsynTimestampValidParam_ = NULL;
  touchProbeAsynTimestampRawParam_ = NULL;
  touchProbeAsynEventTimeParam_  = NULL;
  encoderControlWordParam_      = NULL;
  allowOverUnderFlow_            = true;  // Allow as default
}

bool ecmcEncoder::isPrimary() const {
  return data_ && (data_->control_.primaryEncIndex == index_);
}

int ecmcEncoder::setErrorID(int errorID) {
  if (!isPrimary()) {
    // Keep local error but do not propagate to axis-level error storage.
    return errorID;
  }
  return ecmcError::setErrorID(errorID);
}

int ecmcEncoder::setErrorID(int               errorID,
                            ecmcAlarmSeverity severity) {
  if (!isPrimary()) {
    return errorID;
  }
  return ecmcError::setErrorID(errorID, severity);
}

int ecmcEncoder::setErrorID(const char *fileName,
                            const char *functionName,
                            int         lineNumber,
                            int         errorID) {
  if (!isPrimary()) {
    return errorID;
  }
  return ecmcError::setErrorID(fileName, functionName, lineNumber, errorID);
}

int ecmcEncoder::setErrorID(const char       *fileName,
                            const char       *functionName,
                            int               lineNumber,
                            int               errorID,
                            ecmcAlarmSeverity severity) {
  if (!isPrimary()) {
    return errorID;
  }
  return ecmcError::setErrorID(fileName, functionName, lineNumber, errorID, severity);
}

int64_t ecmcEncoder::getRawPosMultiTurn() {
  // Overflow compensated raw value
  return clampDoubleToInt64(rawPosMultiTurn_);
}

uint64_t ecmcEncoder::getRawPosRegister() {
  // Non overflow compensated raw value
  if (actPosEntryUsesFloatingPoint()) {
    return clampDoubleToUInt64(rawPosDouble_);
  }
  return rawPosUint_;
}

double ecmcEncoder::getRawPosRegisterDouble() {
  return actPosEntryUsesFloatingPoint() ? rawPosDouble_ :
         static_cast<double>(rawPosUint_);
}

uint64_t ecmcEncoder::getRawAbsPosRegister() {
  // Non overflow compensated raw value of abs bits only
  if (actPosEntryUsesFloatingPoint()) {
    return clampDoubleToUInt64(rawAbsPosDouble_);
  }
  return rawAbsPosUint_;
}

ecmcEcDataType ecmcEncoder::getActPosEntryDataType() {
  return getDataType(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION);
}

bool ecmcEncoder::entryTypeIsFloat(ecmcEcDataType type) const {
  return type == ECMC_EC_F32 || type == ECMC_EC_F64;
}

bool ecmcEncoder::actPosEntryUsesFloatingPoint() {
  return entryTypeIsFloat(getActPosEntryDataType());
}

int64_t ecmcEncoder::clampDoubleToInt64(double value) {
  if (!std::isfinite(value)) {
    return 0;
  }
  if (value >= static_cast<double>(std::numeric_limits<int64_t>::max())) {
    return std::numeric_limits<int64_t>::max();
  }
  if (value <= static_cast<double>(std::numeric_limits<int64_t>::min())) {
    return std::numeric_limits<int64_t>::min();
  }
  return static_cast<int64_t>(std::llround(value));
}

uint64_t ecmcEncoder::clampDoubleToUInt64(double value) {
  if (!std::isfinite(value) || value <= 0) {
    return 0;
  }
  if (value >= static_cast<double>(std::numeric_limits<uint64_t>::max())) {
    return std::numeric_limits<uint64_t>::max();
  }
  return static_cast<uint64_t>(std::llround(value));
}

int ecmcEncoder::setScaleNum(double scaleNum) {
  scaleNum_ = scaleNum;

  if (std::abs(scaleDenom_) > 0) {
    scale_ = scaleNum_ / scaleDenom_;
    invScale_ = 1.0 / scale_;
    refreshDelayCompensationConstants();
  }
  return 0;
}

int ecmcEncoder::setScaleDenom(double scaleDenom) {
  scaleDenom_ = scaleDenom;

  if (scaleDenom_ == 0) {
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_ENC_SCALE_DENOM_ZERO);
  }
  scale_ = scaleNum_ / scaleDenom_;
  invScale_ = 1.0 / scale_;
  refreshDelayCompensationConstants();
  return 0;
}

double ecmcEncoder::getScale() {
  return scale_;
}

double ecmcEncoder::getActPos() {
  return actPos_;
}

double ecmcEncoder::getActPosUncompensated() {
  return actPosUncompensated_;
}

void ecmcEncoder::setActPos(double pos) {
  const double rawPos = actPosEntryUsesFloatingPoint() ? rawPosDouble_ :
                        static_cast<double>(rawPosUint_);
  // reset overflow counter
  engOffset_       = 0;
  rawTurnsOld_     = 0;
  rawTurns_        = 0;
  rawPosOffset_    = pos * invScale_ - rawPos;
  rawPosMultiTurn_ = rawPos + rawPosOffset_;

  actPosOld_   = pos;
  actPosLocal_ = pos;

  // Referencing changes coordinates, not physical velocity.
  velocityFilter_->initFilter(0);
  positionFilter_->initFilter(pos);
  delayCompStateValid_ = false;
  actVel_ = actVelLocal_ = 0;
  actPos_ = pos;
}

void ecmcEncoder::referencePowerBackup(double position, bool homed) {
  setActPos(position);
  setHomed(homed);
  velocityFilter_->initFilter(0);
  actVel_ = actVelLocal_ = 0;
  delayCompStateValid_ = false;
}

int ecmcEncoder::setOffset(double offset) {
  engOffset_ = offset;
  return 0;
}

double ecmcEncoder::getOffset() {
  return engOffset_;
}

double ecmcEncoder::getSampleTime() {
  return sampleTimeMs_;
}

double ecmcEncoder::getActVel() {
  return actVel_;
}

int ecmcEncoder::getActPosSlaveId() {
  return getSourceId(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION);
}

void ecmcEncoder::setHomed(bool homed) {
  homed_ = homed;
}

bool ecmcEncoder::getHomed() {
  return homed_;
}

int ecmcEncoder::setType(encoderType encType) {
  switch (encType) {
  case ECMC_ENCODER_TYPE_ABSOLUTE:
    encType_ = encType;
    homed_   = true;
    break;

  case ECMC_ENCODER_TYPE_INCREMENTAL:
    encType_ = encType;
    break;

  default:
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_ENC_TYPE_NOT_SUPPORTED);

    break;
  }

  return 0;
}

encoderType ecmcEncoder::getType() {
  return encType_;
}

/*
* Return updated turns (based on over/underflow)
*/
int64_t ecmcEncoder::handleOverUnderFlow(uint64_t rawPosOld,
                                         uint64_t rawPos,
                                         int64_t  rawTurns,
                                         uint64_t rawLimit,
                                         int      bits) {
  if(!allowOverUnderFlow_) {
    return 0;
  }

  int64_t turns = rawTurns;

  // Only support for over/under flow of datatypes less than 64 bit
  if (bits < 64) {
    // Overflow
    if ((rawPosOld > rawPos) && (rawPosOld - rawPos > rawLimit)) {
      turns++;
    } else {
      // Underflow
      if ((rawPosOld < rawPos) && (rawPos - rawPosOld > rawLimit)) {
        turns--;
      }
    }
  } else {
    turns = 0;
  }
  return turns;
}

int ecmcEncoder::setBits(int bits) {
  if (bits == 0) {
    // Special case.. Need to support this since otherwise axis
    // with external source will lead to config error
    bits_             = 0;
    rawRange_         = 0;
    rawLimit_         = 0;
    totalRawRegShift_ = 0;
    totalRawMask_     = 0;
    return 0;
  }

  int errorCode = setRawMask((uint64_t)(pow(2, bits) - 1));

  if (errorCode) {
    return errorCode;
  }

  return 0;
}

int ecmcEncoder::getBits() {
  return bits_;
}

int ecmcEncoder::setAbsBits(int absBits) {
  if (absBits > bits_) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: Encoder abs. bit count invalid. (abs. bits > total bits) (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_ENC_ABS_BIT_COUNT_INVALID);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_ABS_BIT_COUNT_INVALID);
  }

  // if bits_ is not set
  if (bits_ == 0) {
    bits_ = absBits;
  }

  absBits_     = absBits;
  rawAbsRange_ = pow(2, absBits_);
  rawAbsLimit_ = rawAbsRange_ * ECMC_OVER_UNDER_FLOW_FACTOR;  // Limit for over/under-flow
  return 0;
}

int ecmcEncoder::getAbsBits() {
  return absBits_;
}

int ecmcEncoder::setRawMask(uint64_t mask) {
  int trailingZeros = countTrailingZerosInMask(mask);

  if (trailingZeros < 0) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Encoder raw mask is invalid: mask is zero (0x%x).\n",
           __FILE__, __FUNCTION__, __LINE__, ERROR_ENC_RAW_MASK_INVALID);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_RAW_MASK_INVALID);
  }
  int bitWidth = countBitWidthOfMask(mask, trailingZeros);

  if (bitWidth < 0) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Encoder raw mask is invalid: mask is not continuous (0x%x).\n",
           __FILE__, __FUNCTION__, __LINE__, ERROR_ENC_RAW_MASK_INVALID);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_RAW_MASK_INVALID);
  }

  bits_     = bitWidth;
  rawRange_ = pow(2, bits_) - 1;

  // Limit for over/under-flow
  rawLimit_         = rawRange_ * ECMC_OVER_UNDER_FLOW_FACTOR;
  totalRawRegShift_ = pow(2, trailingZeros) - 1;
  totalRawMask_     = mask;
  return 0;
}

uint64_t ecmcEncoder::getRawMask() {
  return totalRawMask_;
}

double ecmcEncoder::getScaleNum() {
  return scaleNum_;
}

double ecmcEncoder::getScaleDenom() {
  return scaleDenom_;
}

int ecmcEncoder::readHwActPos(bool masterOK, bool domainOK) {
  hwSumAlarmOld_ = hwSumAlarm_;
  hwSumAlarm_    = (!masterOK || !hwActPosDefined_ ||
                    hwErrorAlarm0_ || hwErrorAlarm1_ ||
                    hwErrorAlarm2_ || !domainOK ||
                    (!hwReady_ && hwReadyBitDefined_));

  if (hwSumAlarm_) {
    // do not update if issues
    return 0;
  }

  // The bound entry type is constant for this sample. Re-evaluate next cycle
  // so a configuration-time rebind does not leave cached metadata stale.
  const bool floatingPoint = actPosEntryUsesFloatingPoint();

  uint64_t tempRaw = 0;
  double tempRawDouble = 0;
  int errorCode    = 0;

  // Actual position entry
  // Act position
  if (floatingPoint) {
    errorCode = readDataValueDouble(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION,
                                       &tempRawDouble);
  } else {
    errorCode = readDataValue(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION,
                                 &tempRaw);
  }

  if (errorCode != 0) {
    return errorCode;
  }

  rawPosUintOld_ = rawPosUint_;
  rawPosDoubleOld_ = rawPosDouble_;

  if (floatingPoint) {
    rawPosDouble_ = tempRawDouble;
    rawPosUint_   = clampDoubleToUInt64(rawPosDouble_);
    data_->status_.currentPositionActualRaw = clampDoubleToInt64(rawPosDouble_);
  } else {
    // Filter value with mask
    rawPosUint_ = (totalRawMask_ & tempRaw) - totalRawRegShift_;
    rawPosDouble_ = rawPosUint_;
    data_->status_.currentPositionActualRaw = rawPosUint_;
  }
  const bool wasInitialized = encInitilized_;
  if (!encInitilized_) {
    // if ready bit defined
    if (hwReadyBitDefined_) {
      if (hwReady_ > 0) {
        rawPosUintOld_ = rawPosUint_;
        rawPosDoubleOld_ = rawPosDouble_;
        encInitilized_ = 1;

        if (!data_->status_.statusWord_.instartup) {
          ecmcRtLoggerLogError(
            "%s/%s:%d: INFO (axis %d): Encoder initialized (readybit==OK).\n",
            __FILE__,
            __FUNCTION__,
            __LINE__,
            data_->status_.axisId);
        }
      }
    } else {
      // else latch value at positive edge of masterOK
      // If first valid value (at first hw ok),
      // then store the same position in last cycle value.
      // This to avoid over/underflow since rawPosUintOld_ is initiated to 0.
      // if(!masterOKOld_) {
      if (!hwSumAlarmOld_) {
        rawPosUintOld_ = rawPosUint_;
        rawPosDoubleOld_ = rawPosDouble_;
        encInitilized_ = 1;
        if (!data_->status_.statusWord_.instartup) {
          ecmcRtLoggerLogError(
            "%s/%s:%d: INFO (axis %d): Encoder initialized (domain==true ).\n",
            __FILE__,
            __FUNCTION__,
            __LINE__,
            data_->status_.axisId);
        }
      }
    }
  }

  if (!encInitilized_) {
    return 0;
  }

  if (floatingPoint) {
    rawTurnsOld_ = 0;
    rawTurns_    = 0;
    rawPosMultiTurn_ = rawPosDouble_ + rawPosOffset_;
  } else {
    // Check over/underflow (update turns counter)
    rawTurnsOld_ = rawTurns_;
    rawTurns_    = handleOverUnderFlow(rawPosUintOld_,
                                       rawPosUint_,
                                       rawTurns_,
                                       rawLimit_,
                                       bits_);
    const double rawWrapSpan = static_cast<double>(rawRange_) + 1.0;
    rawPosMultiTurn_ = static_cast<double>(rawTurns_) * rawWrapSpan +
                       static_cast<double>(rawPosUint_) + rawPosOffset_;
  }

  // Calculate absolute encoder data
  if (!floatingPoint && absBits_ > 0) {
    rawAbsPosUintOld_ = rawAbsPosUint_;
    rawAbsPosUint_    = (rawAbsRange_ - 1) & rawPosUint_;  // filter abs bits
    rawAbsPosDoubleOld_ = rawAbsPosDouble_;
    rawAbsPosDouble_    = rawAbsPosUint_;
  } else {
    rawAbsPosUintOld_ = 0;
    rawAbsPosUint_    = 0;
    rawAbsPosDoubleOld_ = 0;
    rawAbsPosDouble_    = 0;
  }

  actPosLocal_ = scale_ * rawPosMultiTurn_ + engOffset_;

  // Apply correction table if lookup table is enabled.
  if (lookupTableEnable_ && homed_) {
    double lookupPos = actPosLocal_;
    const double range = lookupTableRange_;
    if (range > 0) {
      // Most samples within one period need no floating-point remainder.
      if (!(lookupPos >= 0 && lookupPos < range)) {
        if (lookupPos >= 0) {
          lookupPos = fmod(lookupPos, range);
        } else {
          lookupPos = fmod(lookupPos, range) + range;
        }
      }
    }
    actPosLocal_ = actPosLocal_ - lookupTableScale_ * lookupTable_->getValue(lookupPos);
  }

  // If first valid value arrives after master startup, synchronize the
  // velocity baseline after position processing, not on the master edge alone.
  const bool firstValidSample = !wasInitialized;

  const double moduloRange = data_->control_.moduloRange;
  // Check modulo
  if (moduloRange != 0) {
    if (actPosLocal_ >= moduloRange) {
      actPosLocal_ = actPosLocal_ - moduloRange;

      // Reset stuff to be able to run forever
      const double rawPos = floatingPoint ? rawPosDouble_ :
                            static_cast<double>(rawPosUint_);
      engOffset_       = 0;
      rawTurnsOld_     = 0;
      rawTurns_        = 0;
      rawPosOffset_    = actPosLocal_ * invScale_ - rawPos;
      rawPosMultiTurn_ = rawPos + rawPosOffset_;
    }

    if (actPosLocal_ < 0) {
      actPosLocal_ = moduloRange + actPosLocal_;

      // Reset stuff to be able to run forever
      const double rawPos = floatingPoint ? rawPosDouble_ :
                            static_cast<double>(rawPosUint_);
      engOffset_       = 0;
      rawTurnsOld_     = 0;
      rawTurns_        = 0;
      rawPosOffset_    = actPosLocal_ * invScale_ - rawPos;
      rawPosMultiTurn_ = rawPos + rawPosOffset_;
    }
  }

  if (powerFirstSample_) {
    // A changed absolute position after a power cycle is not a velocity step.
    positionFilter_->initFilter(actPosLocal_);
    velocityFilter_->initFilter(0);
    actPosOld_ = actPosLocal_;
    delayCompStateValid_ = false;
    powerFirstSample_ = false;
    powerPositionSync_ = true;
  }
  if (enablePositionFilter_) {
    actPosLocal_ = positionFilter_->getFiltPos(actPosLocal_,
                                               moduloRange);
  }

  if (firstValidSample) {
    velocityFilter_->initFilter(0);
    actPosOld_ = actPosLocal_;
    delayCompStateValid_ = false;
  } else if (!masterOKOld_ && masterOK) {
    actPosOld_ = actPosLocal_;
  }

  // This value belongs to the encoder PDO sample time. Delay compensation
  // below aligns feedback with the trajectory and therefore has another time
  // meaning; hardware position compare must not use that extrapolated value.
  actPosUncompensated_ = actPosLocal_;

  if (!enableDelayTime_) {
    delayCompStateValid_ = false;

    double distTraveled = actPosLocal_ - actPosOld_;

    if (moduloRange != 0) {
      double modThreshold = FILTER_POS_MODULO_OVER_UNDER_FLOW_LIMIT *
                            moduloRange;

      if (distTraveled > modThreshold) {
        distTraveled -= moduloRange;
      } else if (distTraveled < -modThreshold) {
        distTraveled += moduloRange;
      }
    }
    if(enableVelocityFilter_) {
      actVelLocal_ = velocityFilter_->getFiltVelo(distTraveled);
    } else {
      actVelLocal_ = distTraveled * invSampleTime_;
    }
    return 0;
  }

  // Delay compensation path:
  // - estimate velocity from the measured/filtered position only
  // - apply delay compensation afterwards
  // This avoids feeding the compensated position back into the velocity estimate.
  if (!delayCompStateValid_ || (!masterOKOld_ && masterOK)) {
    actPosDelayBaseOld_ = actPosLocal_;
    delayCompStateValid_ = true;
  }

  double distTraveled = actPosLocal_ - actPosDelayBaseOld_;

  if (moduloRange != 0) {
    double modThreshold = FILTER_POS_MODULO_OVER_UNDER_FLOW_LIMIT *
                          moduloRange;

    if (distTraveled > modThreshold) {
      distTraveled -= moduloRange;
    } else if (distTraveled < -modThreshold) {
      distTraveled += moduloRange;
    }
  }

  if(enableVelocityFilter_) {
    actVelLocal_ = velocityFilter_->getFiltVelo(distTraveled);
  } else {
    actVelLocal_ = distTraveled * invSampleTime_;
  }

  double compensation = 0.0;
  // Keep the entry-type check live so relinking an encoder cannot leave stale
  // quantization settings. The numeric limits change only with configuration.
  const bool quantized =
    !floatingPoint && delayCompAbsScale_ > 0.0;
  const double minTrustedVel = quantized ? delayCompMinTrustedVel_ : 0.0;

  if (std::abs(actVelLocal_) >= minTrustedVel) {
    compensation = delayTimeS_ * actVelLocal_;

    // Limit compensation for quantized encoders so a transient velocity spike
    // does not produce a disproportionate position jump.
    if (quantized) {
      if (compensation > delayCompMaxDistance_) {
        compensation = delayCompMaxDistance_;
      } else if (compensation < -delayCompMaxDistance_) {
        compensation = -delayCompMaxDistance_;
      }
    }
  }

  actPosDelayBaseOld_ = actPosLocal_;
  actPosLocal_ += compensation;

  if (moduloRange != 0) {
    if (actPosLocal_ >= moduloRange) {
      actPosLocal_ -= moduloRange;
    } else if (actPosLocal_ < 0) {
      actPosLocal_ += moduloRange;
    }
  }
  return 0;
}

int ecmcEncoder::readHwLatch(bool domainOK) {
  // Encoder latch entries (status and position)
  if (!encLatchFunctEnabled_ || !domainOK) {
    return 0;
  }

  uint64_t tempRaw = 0;
  double tempRawDouble = 0;

  if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_LATCH_STATUS, &tempRaw)) {
    return ERROR_ENC_ENTRY_READ_FAIL;
  }
  encLatchStatusOld_ = encLatchStatus_;
  encLatchStatus_    = tempRaw > 0;
  
  if (entryTypeIsFloat(getDataType(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE))) {
    if (readDataValueDouble(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE,
                               &tempRawDouble)) {
      return ERROR_ENC_ENTRY_READ_FAIL;
    }
    rawEncLatchPos_ = tempRawDouble;
  } else {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE, &tempRaw)) {
      return ERROR_ENC_ENTRY_READ_FAIL;
    }

    // Also treat latched position as actual position (same mask and shift)
    rawEncLatchPos_ = (totalRawMask_ & tempRaw) - totalRawRegShift_;
  }

  // if new latched value then calculate latched value in engineering units
  if (encLatchStatus_ > encLatchStatusOld_) {
    encLatchTimestampValid_ = false;
    if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_LATCH_TIMESTAMP)) {
      if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_LATCH_TIMESTAMP,
                           &encLatchTimestampRaw_)) {
        return ERROR_ENC_ENTRY_READ_FAIL;
      }
      encLatchTimestampValid_ = encLatchTimestampBits_ == 32 ||
                                encLatchTimestampBits_ == 64;
    }
    if (entryTypeIsFloat(getDataType(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE))) {
      rawEncLatchPosMultiTurn_ = rawEncLatchPos_ + rawPosOffset_;
    } else {
      // Calculate multiturn latch value position (raw)
      // Use rawTurnsOld_ since over/under flow might have occured after
      // value was latched in hardware
      int64_t turns = handleOverUnderFlow(rawPosUintOld_,
                                          clampDoubleToUInt64(rawEncLatchPos_),
                                          rawTurnsOld_,
                                          rawLimit_,
                                          bits_);
      const double rawWrapSpan = static_cast<double>(rawRange_) + 1.0;
      rawEncLatchPosMultiTurn_ = static_cast<double>(turns) * rawWrapSpan +
                                 rawEncLatchPos_ + rawPosOffset_;
    }
    actEncLatchPos_ = scale_ * rawEncLatchPosMultiTurn_ +
                      engOffset_;
    ++encLatchSequence_;
    if (touchProbeAutoRearm_ && !touchProbeFunctEnabled_ && encLatchArm_) {
      touchProbeRearmState_ = 1;
    }
  }

  return 0;
}

int ecmcEncoder::readHwTouchProbe(bool domainOK) {
  if (!touchProbeFunctEnabled_ || !domainOK) {
    return 0;
  }

  uint64_t tempRaw = 0;
  double tempRawDouble = 0;

  if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_STATUS,
                       &tempRaw)) {
    return ERROR_ENC_ENTRY_READ_FAIL;
  }
  touchProbeStatusOld_ = touchProbeStatus_;
  touchProbeStatus_    = tempRaw > 0;

  if (entryTypeIsFloat(
        getDataType(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE))) {
    if (readDataValueDouble(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE,
                               &tempRawDouble)) {
      return ERROR_ENC_ENTRY_READ_FAIL;
    }
    rawTouchProbePos_ = tempRawDouble;
  } else {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE,
                         &tempRaw)) {
      return ERROR_ENC_ENTRY_READ_FAIL;
    }
    rawTouchProbePos_ = (totalRawMask_ & tempRaw) - totalRawRegShift_;
  }

  uint64_t timestampRaw = touchProbeTimestampRaw_;
  bool timestampValid = false;
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_TIMESTAMP)) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_TIMESTAMP,
                         &timestampRaw)) {
      return ERROR_ENC_ENTRY_READ_FAIL;
    }
    timestampValid = touchProbeTimestampBits_ == 32 ||
                     touchProbeTimestampBits_ == 64;
  }

  const bool newStored = touchProbeStatus_ > touchProbeStatusOld_;
  const bool newTimestamp = touchProbeStatus_ &&
                            timestampValid &&
                            (!touchProbeTimestampValid_ ||
                             timestampRaw != touchProbeTimestampRaw_);

  if (newStored || newTimestamp) {
    touchProbeTimestampRaw_ = timestampRaw;
    touchProbeTimestampValid_ = timestampValid;
    if (entryTypeIsFloat(
          getDataType(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE))) {
      rawTouchProbePosMultiTurn_ = rawTouchProbePos_ + rawPosOffset_;
    } else {
      const int64_t turns = handleOverUnderFlow(
        rawPosUintOld_,
        clampDoubleToUInt64(rawTouchProbePos_),
        rawTurnsOld_,
        rawLimit_,
        bits_);
      const double rawWrapSpan = static_cast<double>(rawRange_) + 1.0;
      rawTouchProbePosMultiTurn_ = static_cast<double>(turns) * rawWrapSpan +
                                   rawTouchProbePos_ + rawPosOffset_;
    }
    actTouchProbePos_ = scale_ * rawTouchProbePosMultiTurn_ + engOffset_;
    ++touchProbeSequence_;
    if (touchProbeAutoRearm_ && touchProbeArm_) {
      touchProbeRearmState_ = 1;
    }
  }

  return 0;
}

int ecmcEncoder::readHwWarningError(bool domainOK) {
  if (!domainOK) {
    return 0;
  }

  int errorLocal = 0;

  // Check warning link. Think about forwarding warning info to motor record somehow
  if (hwWarningDefined_) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_WARNING, &hwWarning_)) {
      hwWarning_    = 0;
      hwWarningOld_ = 0;
      errorLocal    = ERROR_ENC_WARNING_READ_ENTRY_FAIL;
    }

    if ((hwWarning_ > 0) && (hwWarningOld_ == 0)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: WARNING (axis %d): Encoder hardware in warning state.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId);
    }

    if ((hwWarning_ == 0) && (hwWarningOld_ > 0)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: INFO (axis %d): Encoder hardware warning state cleared.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId);
    }
    hwWarningOld_ = hwWarning_;
  }

  // check alarm 0
  if (hwErrorAlarm0Defined_ ) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_ALARM_0, &hwErrorAlarm0_)) {
      hwErrorAlarm0_    = 0;
      hwErrorAlarm0Old_ = 0;
      errorLocal        = ERROR_ENC_ALARM_READ_ENTRY_FAIL;
    }

    // Set Alarm
    if (hwErrorAlarm0_ && isPrimary()) {
      data_->control_.controlWord_.enableCmd = 0;
      errorLocal             = ERROR_ENC_HW_ALARM_0;
    }
    hwErrorAlarm0Old_ = hwErrorAlarm0_;
  }

  // check alarm 1
  if (hwErrorAlarm1Defined_) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_ALARM_1, &hwErrorAlarm1_)) {
      hwErrorAlarm1_    = 0;
      hwErrorAlarm1Old_ = 0;
      errorLocal        = ERROR_ENC_ALARM_READ_ENTRY_FAIL;
    }

    // Set Alarm
    if (hwErrorAlarm1_ && isPrimary()) {
      data_->control_.controlWord_.enableCmd = 0;
      errorLocal             = ERROR_ENC_HW_ALARM_1;
    }
    hwErrorAlarm1Old_ = hwErrorAlarm1_;
  }

  // check alarm 2
  if (hwErrorAlarm2Defined_) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_ALARM_2, &hwErrorAlarm2_)) {
      hwErrorAlarm2_    = 0;
      hwErrorAlarm2Old_ = 0;
      errorLocal        = ERROR_ENC_ALARM_READ_ENTRY_FAIL;
    }

    // Set Alarm
    if (hwErrorAlarm2_ && isPrimary()) {
      data_->control_.controlWord_.enableCmd = 0;
      errorLocal             = ERROR_ENC_HW_ALARM_2;
    }
    hwErrorAlarm2Old_ = hwErrorAlarm2_;
  }
  if(isPrimary()) {
    return errorLocal;
  } else {
    setWarningID(errorLocal);
  }

  return 0;
}

// Check that encoder is ready during runtime (and enabled)
int ecmcEncoder::readHwReady(bool domainOK) {
  if (!domainOK) {
    return 0;
  }

  if (hwReadyBitDefined_) {
    if (readDataValue(ECMC_ENCODER_ENTRY_INDEX_READY, &hwReady_)) {
      hwReady_ = 0;
      return ERROR_ENC_READY_READ_ENTRY_FAIL;
    }

    // invert if needed
    if (hwReadyInvert_) {
      hwReady_ = !hwReady_;
    }

    if ( hwReady_ == 0) {
      // Loss of ready is expected only while deliberately off or warming up.
      // Once ready, retain the normal active-feedback fault handling.
      if (powerEnabled_ && powerState_ != 3) return 0;
      if (isPrimary()) {
        // Cancel active and pending enable requests. The RT drive/brake path
        // consumes status.enable, not just the external command bit.
        data_->control_.controlWord_.enableCmd = false;
        data_->status_.statusWord_.enable = false;
      }
      return ERROR_ENC_NOT_READY;
    }
  }

  return 0;
}

int ecmcEncoder::setPowerControl(int control) {
  if (control < 0 || (control & ~1) || (control && !powerEnabled_))
    return ERROR_ENC_POWER_CONFIG;
  if (data_->control_.controlWord_.blockCom || data_->status_.statusWord_.blocked)
    return ERROR_AXIS_BLOCKED;
  if (control == powerControl_) return 0;
  powerControl_ = control;
  powerIdleOff_ = false;
  powerIdleElapsedS_ = 0;
  powerReleasePending_ = !control && powerOn_;
  updateControlWord();
  return 0;
}

int ecmcEncoder::setPowerEnable(bool enable) {
  if (powerOn_ || data_->status_.statusWord_.enable || data_->status_.statusWord_.enabled)
    return ERROR_AXIS_BUSY;
  // Power cycling incremental feedback loses its reference. The first version
  // intentionally supports absolute encoders, including BiSS, only.
  if (enable && (encType_ != ECMC_ENCODER_TYPE_ABSOLUTE ||
                 !checkDataExist(ECMC_ENCODER_ENTRY_INDEX_POWER) ||
                 validateData(ECMC_ENCODER_ENTRY_INDEX_POWER)))
    return ERROR_ENC_POWER_CONFIG;
  if (!enable && powerControl_) return ERROR_AXIS_BUSY;
  if (enable != powerEnabled_) {
    data_->powerEnabledEncoderCount_ += enable ? 1 : -1;
    powerEnabled_ = enable;
  }
  powerReleasePending_ = false;
  powerIdleOff_ = false;
  powerIdleElapsedS_ = 0;
  powerRequested_ = false;
  powerOn_ = false;
  powerState_ = enable ? 1 : 0;
  powerElapsedS_ = 0;
  powerReadyCycles_ = 0;
  publishStatusWord();
  return 0;
}

int ecmcEncoder::setPowerPolarity(bool activeHigh) {
  if (powerOn_ || data_->status_.statusWord_.enable || data_->status_.statusWord_.enabled)
    return ERROR_AXIS_BUSY;
  powerActiveHigh_ = activeHigh;
  return 0;
}

int ecmcEncoder::setPowerDelay(double seconds) {
  if (powerOn_) return ERROR_AXIS_BUSY;
  if (!std::isfinite(seconds) || seconds < 0 || seconds >= powerTimeoutS_)
    return ERROR_ENC_POWER_CONFIG;
  powerDelayS_ = seconds;
  return 0;
}

int ecmcEncoder::setPowerTimeout(double seconds) {
  if (powerOn_) return ERROR_AXIS_BUSY;
  if (!std::isfinite(seconds) || seconds <= powerDelayS_)
    return ERROR_ENC_POWER_CONFIG;
  powerTimeoutS_ = seconds;
  return 0;
}

int ecmcEncoder::setPowerOffDelay(double seconds) {
  if (powerOn_) return ERROR_AXIS_BUSY;
  if (!std::isfinite(seconds) || seconds < 0) return ERROR_ENC_POWER_CONFIG;
  powerOffDelayS_ = seconds;
  return 0;
}

void ecmcEncoder::wakePower() {
  powerIdleOff_ = false;
  powerIdleElapsedS_ = 0;
  powerRequested_ = true;
}

void ecmcEncoder::updatePowerIdle(bool settled) {
  if (!powerEnabled_ || powerIdleOff_) return;
  if (powerControl_) { powerIdleElapsedS_ = 0; return; }
  if (powerState_ != 3 || !settled) {
    powerIdleElapsedS_ = 0;
    return;
  }
  powerIdleElapsedS_ += data_->status_.sampleTime;
  if (powerIdleElapsedS_ >= powerOffDelayS_) {
    powerIdleOff_ = true;
    powerReleasePending_ = false;
  }
}

void ecmcEncoder::publishStatusWord() {
  updateControlWord();
  // Configured probes publish the same backing word after encoder outputs.
  if (encoderControlWordParam_ && !touchProbeAsynParamsCreated_) {
    encoderControlWordParam_->refreshParamRT(0);
  }
  statusWord_ = (powerEnabled_ ? ECMC_ENC_STATUS_POWER_ENABLED : 0u) |
    (powerOn_ ? ECMC_ENC_STATUS_POWER_ON : 0u) |
    (!encLocalErrorId_ && domainOK_ && hwReady() ? ECMC_ENC_STATUS_READY : 0u) |
    (homed_ ? ECMC_ENC_STATUS_HOMED : 0u) |
    (encType_ == ECMC_ENCODER_TYPE_ABSOLUTE ? ECMC_ENC_STATUS_ABSOLUTE : 0u) |
    ((static_cast<uint32_t>(powerState_) << ECMC_ENC_STATUS_POWER_STATE_SHIFT) &
      ECMC_ENC_STATUS_POWER_STATE_MASK);
  if (statusWordParam_ && statusWord_ != statusWordOld_) {
    statusWordParam_->refreshParamRT(1);
    statusWordOld_ = statusWord_;
  }
}

bool ecmcEncoder::consumePowerPositionSync() {
  const bool pending = powerPositionSync_;
  powerPositionSync_ = false;
  return pending;
}

bool ecmcEncoder::updatePower(bool masterOK, bool domainOK) {
  if (powerError_) {
    if (!data_->status_.statusWord_.enabled) powerOn_ = false;
    powerState_ = 4;
    return false;
  }
  // A completed, settled move may release feedback power while holding torque.
  // Ordinary disable still retains feedback until amplifier ramp-down finishes.
  const bool allowManual = data_->status_.statusWord_.instartup || data_->status_.errorCode == 0;
  if (!allowManual) powerReleasePending_ = false;
  const bool request = powerRequested_ || (allowManual && (powerControl_ || powerReleasePending_));
  if (!request && (!powerOn_ || powerIdleOff_ || !data_->status_.statusWord_.enabled)) {
    powerOn_ = false;
    powerState_ = 1;
    powerElapsedS_ = 0;
    powerReadyCycles_ = 0;
    hwReady_ = 0;
    encInitilized_ = false;
    return false;
  }
  if (!powerOn_) {
    powerOn_ = true;
    powerState_ = 2;
    powerElapsedS_ = 0;
    powerReadyCycles_ = 0;
    powerFirstSample_ = true;
    encInitilized_ = false;
    return false; // Transmit the relay command before crediting elapsed time.
  }
  if (powerState_ == 3) return true;
  powerElapsedS_ += data_->status_.sampleTime;
  if (masterOK && domainOK) {
    const int error = readHwReady(domainOK);
    if (error) {
      powerError_ = error;
      encLocalErrorId_ = error;
      return false;
    }
    if (powerElapsedS_ >= powerDelayS_ && (!hwReadyBitDefined_ || hwReady_)) {
      if (++powerReadyCycles_ >= 2) {
        powerState_ = 3;
        return true; // readEntries must obtain a valid position in this cycle.
      }
    } else powerReadyCycles_ = 0;
  } else powerReadyCycles_ = 0;
  if (powerElapsedS_ >= powerTimeoutS_) {
    powerError_ = ERROR_ENC_POWER_TIMEOUT;
    encLocalErrorId_ = powerError_;
    powerState_ = 4;
    powerOn_ = false;
  }
  return false;
}

int ecmcEncoder::hwReady() {
  if (powerEnabled_ && powerState_ != 3) return 0;
  if (getErrorID()) {
    return 0;
  }

  if (data_->status_.statusWord_.encsource == ECMC_DATA_SOURCE_INTERNAL) {
    if (!encInitilized_ || (hwReadyBitDefined_ && (hwReady_ == 0))) {      
      return 0;
    }
  }

  // Ok
  return 1;
}

double ecmcEncoder::readEntries(bool masterOK) {
  int errorLocal = 0;

  actPosOld_ = actPos_;

  domainOK_ = checkAllDataValid();

  const bool readFeedback = !powerEnabled_ || updatePower(masterOK, domainOK_);
  if (readFeedback) {
    // Ensure that no errors
    errorLocal = readHwWarningError(domainOK_);

    if (errorLocal) {
      encLocalErrorId_ = errorLocal;
    }

    if (hwReadyBitDefined_ && domainOK_) {
      errorLocal = readHwReady(domainOK_);
      if (errorLocal && !encLocalErrorId_) {
        encLocalErrorId_ = errorLocal;
      }
    }

    errorLocal = readHwActPos(masterOK, domainOK_);

    if (errorLocal && !encLocalErrorId_) {
      encLocalErrorId_ = errorLocal;
    }

    if (encLatchFunctEnabled_ && domainOK_) {
      errorLocal = readHwLatch(domainOK_);
      if (errorLocal && !encLocalErrorId_) {
        encLocalErrorId_ = errorLocal;
      }
    }

    if (touchProbeFunctEnabled_ && domainOK_) {
      errorLocal = readHwTouchProbe(domainOK_);
      if (errorLocal && !encLocalErrorId_) {
        encLocalErrorId_ = errorLocal;
      }
    }
  } else {
    // Unpowered hardware may report zero/garbage. Retain the last valid sample.
    actPosLocal_ = actPos_;
    actVelLocal_ = 0;
  }

  if (powerEnabled_ && encLocalErrorId_) {
    powerError_ = encLocalErrorId_;
    powerState_ = 4;
  }
  publishStatusWord();

  actPos_ = actPosLocal_;
  actVel_ = actVelLocal_;

  // Update Asyn
  encPosAct_->refreshParamRT(0);
  encVelAct_->refreshParamRT(0);

  // Only set axis error id if primary
  if(encLocalErrorId_ && isPrimary()) {
    // Later successful sub-reads can reset errorLocal to zero. Publish the
    // latched encoder error rather than the result of the last sub-read.
    setErrorID(__FILE__, __FUNCTION__, __LINE__, encLocalErrorId_);
  }
  
  // update error id asyn param
  if(encLocalErrorId_ != encLocalErrorIdOld_) {    
    encErrId_->refreshParamRT(1);
  }

  masterOKOld_ = masterOK;
  encLocalErrorIdOld_ = encLocalErrorId_;

  return actPos_;
}

int ecmcEncoder::writeEntries() {
  if (!domainOK_) {
    return 0;
  }

  if (powerEnabled_) {
    const uint64_t value = powerOn_ == powerActiveHigh_;
    if (writeDataValue(ECMC_ENCODER_ENTRY_INDEX_POWER, value)) {
      powerError_ = ERROR_ENC_ENTRY_WRITE_FAIL;
      encLocalErrorId_ = powerError_;
      powerState_ = 4;
      publishStatusWord();
      return powerError_;
    }
  }

  const bool latchTouchProbeMode = touchProbeAutoRearm_ &&
                                   !touchProbeFunctEnabled_;
  if (encLatchFunctEnabled_ && encLatchControlEnabled_) {
    if (latchIdleReadPending_) {
      uint64_t value = 0;
      int error = readDataBits(ECMC_ENCODER_ENTRY_INDEX_LATCH_CONTROL,
                                  encLatchControlBits_, &value);
      if (error) return error;
      encLatchControlWordIdle_ = value & ~encLatchControlWordArm_;
      latchIdleReadPending_ = false;
    }
    if (latchTouchProbeMode && touchProbeRearmState_ == 2 &&
        !encLatchStatus_) {
      touchProbeRearmState_ = 0;
    }
    // Arm latch or Idle
    uint64_t wordToWrite = encLatchControlWordIdle_;
    if(encLatchArm_ &&
       (!latchTouchProbeMode || touchProbeRearmState_ == 0)) {
      wordToWrite = encLatchControlWordArm_;
    }
    // Note start bit is already stored in entry
    if (writeDataBits(ECMC_ENCODER_ENTRY_INDEX_LATCH_CONTROL,
                            encLatchControlBits_, wordToWrite)) {
        encLocalErrorId_ = ERROR_ENC_ENTRY_WRITE_FAIL;  // Write to error id will happen in readEntries        
    } else if (latchTouchProbeMode && touchProbeRearmState_ == 1) {
      // Guarantee at least one transmitted idle cycle before waiting for the
      // terminal's stored flag to clear.
      touchProbeRearmState_ = 2;
    } else if (latchTouchProbeMode && touchProbeRearmState_ == 2) {
      // If the stored flag low phase was missed between cycles, do not remain
      // idle forever. The terminal has now received an idle command for at
      // least one complete cycle, so allow the next cycle to arm again.
      touchProbeRearmState_ = 0;
    } else if (encLatchControlDisablePending_) {
      encLatchControlEnabled_ = false;
      encLatchControlDisablePending_ = false;
    }
    //printf("Writing arm cmd: %" PRIu64 "\n",wordToWrite);
  }

  if (touchProbeFunctEnabled_ && touchProbeControlEnabled_) {
    if (touchProbeIdleReadPending_) {
      uint64_t value = 0;
      int error = readDataBits(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_CONTROL,
                                  touchProbeControlBits_, &value);
      if (error) return error;
      touchProbeControlWordIdle_ = value & ~touchProbeControlWordArm_;
      touchProbeIdleReadPending_ = false;
    }
    if (touchProbeAutoRearm_ && touchProbeRearmState_ == 2 &&
        !touchProbeStatus_) {
      touchProbeRearmState_ = 0;
    }
    uint64_t wordToWrite = touchProbeControlWordIdle_;
    if(touchProbeArm_ &&
       (!touchProbeAutoRearm_ || touchProbeRearmState_ == 0)) {
      wordToWrite = touchProbeControlWordArm_;
    }
    if (writeDataBits(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_CONTROL,
                         touchProbeControlBits_,
                         wordToWrite)) {
      encLocalErrorId_ = ERROR_ENC_ENTRY_WRITE_FAIL;
    } else if (touchProbeAutoRearm_ && touchProbeRearmState_ == 1) {
      touchProbeRearmState_ = 2;
    } else if (touchProbeAutoRearm_ && touchProbeRearmState_ == 2) {
      // If the stored flag low phase was missed between cycles, do not remain
      // idle forever. The terminal has now received an idle command for at
      // least one complete cycle, so allow the next cycle to arm again.
      touchProbeRearmState_ = 0;
    } else if (touchProbeControlDisablePending_) {
      touchProbeControlEnabled_ = false;
      touchProbeControlDisablePending_ = false;
    }
  }

  int errorCode = 0;

  // write reset
  if (hwResetDefined_) {
    errorCode =
      writeDataValue(ECMC_ENCODER_ENTRY_INDEX_RESET,
                        (uint64_t)hwReset_);
    hwReset_ = 0;
    if(errorCode) {
      encLocalErrorId_ = errorCode;
    }
  }

  return 0;
}

int ecmcEncoder::validate() {
  int errorCode = 0;

  if (powerEnabled_ &&
      (encType_ != ECMC_ENCODER_TYPE_ABSOLUTE ||
       !checkDataExist(ECMC_ENCODER_ENTRY_INDEX_POWER) ||
       validateData(ECMC_ENCODER_ENTRY_INDEX_POWER))) {
    return setErrorID(ERROR_ENC_POWER_CONFIG);
  }

  if (sampleTimeMs_ <= 0) {
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_INVALID_SAMPLE_TIME);
  }

  if (scaleDenom_ == 0) {
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_SCALE_DENOM_ZERO);
  }

  if ((encType_ != ECMC_ENCODER_TYPE_ABSOLUTE) &&
      (encType_ != ECMC_ENCODER_TYPE_INCREMENTAL)) {
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_ENC_TYPE_NOT_SUPPORTED);
  }

  hwActPosDefined_ = false;


  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION);
    if (errorCode && data_->status_.statusWord_.encsource == ECMC_DATA_SOURCE_INTERNAL) {
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_ENC_ENTRY_NULL);
    }
    hwActPosDefined_ = errorCode == 0;
  }

  if (hwActPosDefined_ && actPosEntryUsesFloatingPoint()) {
    if ((bits_ > 0) || (absBits_ > 0)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: WARNING (axis %d): Encoder actual-position entry is floating point. Configured bits=%d and absBits=%d will be ignored.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId,
        bits_,
        absBits_);
    }
  }

  // Check if latch entries are linked then "enable" latch funct
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_LATCH_STATUS) &&
      checkDataExist(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE)  &&
      checkDataExist(ECMC_ENCODER_ENTRY_INDEX_LATCH_CONTROL)) {
    encLatchFunctEnabled_ = !validateData(
      ECMC_ENCODER_ENTRY_INDEX_LATCH_STATUS) &&
                            !validateData(ECMC_ENCODER_ENTRY_INDEX_LATCH_VALUE)
                            &&
                            !validateData(
      ECMC_ENCODER_ENTRY_INDEX_LATCH_CONTROL);
  } else {
    encLatchFunctEnabled_ = false;
  }

  encLatchTimestampBits_ = 0;
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_LATCH_TIMESTAMP)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_LATCH_TIMESTAMP);
    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    errorCode = getDataBitCount(ECMC_ENCODER_ENTRY_INDEX_LATCH_TIMESTAMP,
                                 &encLatchTimestampBits_);
    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    if (encLatchTimestampBits_ != 32 && encLatchTimestampBits_ != 64) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                        ERROR_EC_ENTRY_INVALID_BIT_LENGTH);
    }
  }

  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_STATUS) &&
      checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE)  &&
      checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_CONTROL)) {
    touchProbeFunctEnabled_ = !validateData(
      ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_STATUS) &&
                              !validateData(
      ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_VALUE) &&
                              !validateData(
      ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_CONTROL);
  } else {
    touchProbeFunctEnabled_ = false;
  }

  touchProbeTimestampBits_ = 0;
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_TIMESTAMP)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_TIMESTAMP);
    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    errorCode = getDataBitCount(
      ECMC_ENCODER_ENTRY_INDEX_TOUCH_PROBE_TIMESTAMP,
      &touchProbeTimestampBits_);
    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    if (touchProbeTimestampBits_ != 32 && touchProbeTimestampBits_ != 64) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                        ERROR_EC_ENTRY_INVALID_BIT_LENGTH);
    }
  }

  // Check reset link
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_RESET)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_RESET);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwResetDefined_ = true;
  }

  // Check warning link
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_WARNING)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_WARNING);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwWarningDefined_ = true;
  }

  // Check alarm link 0
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_ALARM_0)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_ALARM_0);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwErrorAlarm0Defined_ = true;
  }

  // Check alarm link 1
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_ALARM_1)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_ALARM_1);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwErrorAlarm1Defined_ = true;
  }

  // Check alarm link 2
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_ALARM_2)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_ALARM_2);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwErrorAlarm2Defined_ = true;
  }

  // Check ready link
  if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_READY)) {
    errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_READY);

    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    hwReadyBitDefined_ = true;
  }

  // Check hw trigged homing
  if (homeSeqId_ == ECMC_SEQ_HOME_TRIGG_EXTERN) {
    if (checkDataExist(ECMC_ENCODER_ENTRY_INDEX_STAT_HOME) &&
        checkDataExist(ECMC_ENCODER_ENTRY_INDEX_TRIGG_HOME)) {
      errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_STAT_HOME);

      if (errorCode) {
        return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
      }

      errorCode = validateData(ECMC_ENCODER_ENTRY_INDEX_TRIGG_HOME);

      if (errorCode) {
        return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
      }

      // Everything is fine..
      hwTriggedHomingEnabled_ = true;
    } else {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Axis[%d]: Encoder homing hardware links are invalid for ECMC_SEQ_HOME_TRIGG_EXTERN (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId,
        ERROR_ENC_HOME_TRIGG_LINKS_INVALID);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_ENC_HOME_TRIGG_LINKS_INVALID);
    }
  }

  if (encPosAct_ == NULL) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Encoder[%d] encPosAct_ asyn parameter object is NULL (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      index_,
      ERROR_ENC_ASYN_PARAM_NULL);

    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_ENC_ASYN_PARAM_NULL);
  }

  if (encVelAct_ == NULL) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Encoder[%d] encVelAct_ asyn parameter object is NULL (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      index_,
      ERROR_ENC_ASYN_PARAM_NULL);

    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_ENC_ASYN_PARAM_NULL);
  }

  return 0;
}

// Set encoder value to zero at startup if incremental
int ecmcEncoder::setToZeroIfRelative() {
  if ((encType_ == ECMC_ENCODER_TYPE_INCREMENTAL) && !homed_) {
    setActPos(0);
  }
  return 0;
}

int ecmcEncoder::countTrailingZerosInMask(uint64_t mask) {
  if (mask == 0) {
    return -1;
  }
  int zeros = 0;

  while (mask % 2 == 0) {
    zeros++;
    mask >>= 1;
  }
  return zeros;
}

// Count bit width of mask
int ecmcEncoder::countBitWidthOfMask(uint64_t mask, int trailZeros) {
  // Shift away trailing zeros
  mask = mask >> trailZeros;
  uint64_t maskNoTrailingZeros = mask;

  // Count all ones in a "row" (without zeros)
  int ones = 0;

  while (mask & 1) {
    ones += 1;
    mask  = mask >> 1;
  }

  // ensure no more ones in more significant part (must be a cont. ones)
  if (maskNoTrailingZeros > (pow(2, ones) - 1)) {
    return -1;
  }
  return ones;
}

/*
* Return if encoder latch entries are linked and valid
*/
bool ecmcEncoder::getLatchFuncEnabled() {
  return encLatchFunctEnabled_;
}

bool ecmcEncoder::getTouchProbeFuncEnabled() {
  return touchProbeFunctEnabled_;
}

void ecmcEncoder::setLatchControlEnabled(bool enable) {
  if (enable) {
    encLatchControlEnabled_ = true;
    encLatchControlDisablePending_ = false;
    updateControlWord();
    return;
  }

  encLatchArm_ = false;
  if (encLatchControlEnabled_) {
    encLatchControlDisablePending_ = true;
  } else {
    encLatchControlDisablePending_ = false;
  }
  updateControlWord();
}

bool ecmcEncoder::getLatchControlEnabled() {
  return encLatchControlEnabled_;
}

void ecmcEncoder::setTouchProbeControlEnabled(bool enable) {
  if (enable) {
    touchProbeControlEnabled_ = true;
    touchProbeControlDisablePending_ = false;
    updateControlWord();
    return;
  }

  touchProbeArm_ = false;
  if (touchProbeControlEnabled_) {
    touchProbeControlDisablePending_ = true;
  } else {
    touchProbeControlDisablePending_ = false;
  }
  updateControlWord();
}

/*
* Arm encoder hardware latch
*/
void ecmcEncoder::setArmLatch(bool arm) {

  // Capture the idle word in the cyclic writer once the domain is valid.
  if(!encLatchArm_ && arm) {
    latchIdleReadPending_ = true;
  }
  encLatchArm_ = arm;
  if (!arm) {
    touchProbeRearmState_ = 0;
  } else if (touchProbeAutoRearm_) {
    // Always transmit idle for at least one complete cycle before arming in
    // touch-probe mode. This makes manual and automatic re-arm deterministic
    // even if the terminal's stored flag low phase is missed between cycles.
    touchProbeRearmState_ = 2;
  }
  updateControlWord();
}

void ecmcEncoder::setArmTouchProbe(bool arm) {
  if(!touchProbeArm_ && arm) {
    touchProbeIdleReadPending_ = true;
  }
  touchProbeArm_ = arm;
  if (!arm) {
    touchProbeRearmState_ = 0;
  } else if (touchProbeAutoRearm_) {
    // Always transmit idle for at least one complete cycle before arming in
    // touch-probe mode. This makes manual and automatic re-arm deterministic
    // even if the terminal's stored flag low phase is missed between cycles.
    touchProbeRearmState_ = 2;
  }
  updateControlWord();
}

void ecmcEncoder::setTouchProbeAutoRearm(bool enable) {
  if (touchProbeAutoRearm_ == enable) {
    updateControlWord();
    return;
  }
  touchProbeAutoRearm_ = enable;
  touchProbeRearmState_ = 0;
  updateControlWord();
}

bool ecmcEncoder::getArmTouchProbe() {
  return touchProbeArm_;
}

/*
* Return arm state of encoder hardware latch
*/
bool ecmcEncoder::getArmLatch() {
  return encLatchArm_;
}

/*
* New value latched (only high during one cycle)
*/
bool ecmcEncoder::getNewValueLatched() {
  return encLatchStatus_ > encLatchStatusOld_;
}

/*
* Return last latched encoder value in engineering units
*/
double ecmcEncoder::getLatchPosEng() {
  return actEncLatchPos_;
}

double ecmcEncoder::getTouchProbePosEng() const {
  return touchProbeFunctEnabled_ ? actTouchProbePos_ : actEncLatchPos_;
}

ecmcEcTimedValue<double> ecmcEncoder::getLatchTimedValue(
  uint64_t nearbyDcTimeNs) const {
  ecmcEcTimedValue<double> result;
  if (!encLatchSequence_) {
    return result;
  }
  result.value = actEncLatchPos_;
  result.sequence = encLatchSequence_;
  result.valid = true;
  result.eventTimeNs = nearbyDcTimeNs;
  result.quality = ecmcEcTimeQuality::CYCLE_BOUNDED;
  result.uncertaintyNs = static_cast<uint32_t>(sampleTimeMs_ * 1.0e6);
  if (encLatchTimestampValid_) {
    result.eventTimeNs = encLatchTimestampBits_ == 32 ?
      ecmcEcExtendDcTimestamp32(
        static_cast<uint32_t>(encLatchTimestampRaw_), nearbyDcTimeNs) :
      encLatchTimestampRaw_;
    result.quality = ecmcEcTimeQuality::HARDWARE_TIMESTAMP;
    result.uncertaintyNs = 0;
  }
  return result;
}

ecmcEcTimedValue<double> ecmcEncoder::getTouchProbeTimedValue(
  uint64_t nearbyDcTimeNs) const {
  if (!touchProbeFunctEnabled_) {
    return getLatchTimedValue(nearbyDcTimeNs);
  }

  ecmcEcTimedValue<double> result;
  if (!touchProbeSequence_) {
    return result;
  }
  result.value = actTouchProbePos_;
  result.sequence = touchProbeSequence_;
  result.valid = true;
  result.eventTimeNs = nearbyDcTimeNs;
  result.quality = ecmcEcTimeQuality::CYCLE_BOUNDED;
  result.uncertaintyNs = static_cast<uint32_t>(sampleTimeMs_ * 1.0e6);
  if (touchProbeTimestampValid_) {
    result.eventTimeNs = touchProbeTimestampBits_ == 32 ?
      ecmcEcExtendDcTimestamp32(
        static_cast<uint32_t>(touchProbeTimestampRaw_), nearbyDcTimeNs) :
      touchProbeTimestampRaw_;
    result.quality = ecmcEcTimeQuality::HARDWARE_TIMESTAMP;
    result.uncertaintyNs = 0;
  }
  return result;
}

uint64_t ecmcEncoder::getTouchProbeSequence() const {
  return touchProbeFunctEnabled_ ? touchProbeSequence_ : encLatchSequence_;
}

uint64_t ecmcEncoder::getTouchProbeTimestampRaw() const {
  return touchProbeFunctEnabled_ ? touchProbeTimestampRaw_ :
                                   encLatchTimestampRaw_;
}

int ecmcEncoder::getTouchProbeTimestampBits() const {
  return touchProbeFunctEnabled_ ? touchProbeTimestampBits_ :
                                   encLatchTimestampBits_;
}

uint64_t ecmcEncoder::getLatchSequence() const {
  return encLatchSequence_;
}

uint64_t ecmcEncoder::getLatchTimestampRaw() const {
  return encLatchTimestampRaw_;
}

int ecmcEncoder::getLatchTimestampBits() const {
  return encLatchTimestampBits_;
}

/*
* Over or underflow occured
*/
ecmcOverUnderFlowType ecmcEncoder::getOverUnderflow() {
  if (rawTurnsOld_ > rawTurns_) {
    return ECMC_ENC_UNDERFLOW;
  } else if (rawTurnsOld_ < rawTurns_) {
    return ECMC_ENC_OVERFLOW;
  }
  return ECMC_ENC_NORMAL;
}

/*
* absolute range in engineering units
*/
double ecmcEncoder::getAbsRangeEng() {
  return std::abs(rawAbsRange_ * scale_);
}

/*
* absolute range in counts
*/
int64_t ecmcEncoder::getAbsRangeRaw() {
  return rawAbsRange_;
}

/*
* Set velocity filter size (to get stable velocity
  if resolution is poor compared to sample rate)
*/
int ecmcEncoder::setVeloFilterSize(size_t size) {
  if (size < 1) {
    size = 1;
  }
  const int errorCode = velocityFilter_->setFilterSize(size);
  if (!errorCode) {
    refreshDelayCompensationConstants();
  }
  return errorCode;
}

int ecmcEncoder::getVeloFilterSize() {
  return (int)velocityFilter_->getFilterSize();
}

/*
* Set position filter size (to get stable position
  if resolution is poor compared to sample rate)
*/
int ecmcEncoder::setPosFilterSize(size_t size) {
  const int errorCode = positionFilter_->setFilterSize(size);
  if (!errorCode) {
    enablePositionFilter_ = size > 1;
  }
  return errorCode;
}

int ecmcEncoder::getPosFilterSize() {
  return (int)positionFilter_->getFilterSize();
}

/*
* Set position filter enable (to get stable position
  if resolution is poor compared to sample rate)
*/
int ecmcEncoder::setPosFilterEnable(bool enable) {
  if (enable && positionFilter_->getFilterSize() == 0) {
    return ERROR_MAIN_FILTER_INVALID_SIZE;
  }
  enablePositionFilter_ = enable;
  return 0;
}

int ecmcEncoder::getPosFilterEnable() {
  return enablePositionFilter_;
}

int ecmcEncoder::setVelFilterEnable(bool enable) {
  enableVelocityFilter_ = enable;
  refreshDelayCompensationConstants();
  return 0;
}

int ecmcEncoder::getVelFilterEnable() {
  return enableVelocityFilter_;
}

void ecmcEncoder::errorReset() {
  // Reset hardware if needed
  if (hwResetDefined_) {
    hwReset_ = 1;
  }
  
  encLocalErrorId_ = 0;
  const bool restartPower = powerError_ != 0;
  powerError_ = 0;
  if (powerEnabled_ && restartPower) {
    powerState_ = powerOn_ ? 2 : 1;
    powerReadyCycles_ = 0;
    powerElapsedS_ = 0;
  }
    
  ecmcDataLink::errorReset();
  ecmcError::errorReset();
}

// encIndex starts from 1
int ecmcEncoder::setRefToOtherEncAtStartup(int encIndex) {
  // refEncIndex_ starts from 0
  refEncIndex_ = encIndex - 1;
  return 0;
}

// refEncIndex_ starts from 0
int ecmcEncoder::getRefToOtherEncAtStartup() {
  return refEncIndex_;
}

uint8_t * ecmcEncoder::getActPosPtr() {
  return (uint8_t *)&actPos_;
}

uint8_t * ecmcEncoder::getActVelPtr() {
  return (uint8_t *)&actVel_;
}

int ecmcEncoder::setRefAtHoming(int refEnable) {
  // do not change if -1. Allow ecmccfg to set default value
  if (refEnable < 0) {
    return 0;
  }

  refDuringHoming_ = refEnable;
  return 0;
}

bool ecmcEncoder::getRefAtHoming() {
  return refDuringHoming_;
}

void ecmcEncoder::setHomeLatchCountOffset(int count) {
  homeLatchCountOffset_ = count;
}

int ecmcEncoder::getHomeLatchCountOffset() {
  return homeLatchCountOffset_;
}

int ecmcEncoder::initAsyn() {
  int localIndex = index_ + 1;  // For naming of params
  // Add Asynparms for new encoder
  if (asynPortDriver_ == NULL) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Axis[%d]: AsynPortDriver object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           data_->status_.axisId,
           ERROR_AXIS_ASYN_PORT_OBJ_NULL);
    return ERROR_AXIS_ASYN_PORT_OBJ_NULL;
  }

  char  buffer[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  char *name                  = NULL;
  unsigned int charCount      = 0;
  ecmcAsynDataItem *paramTemp = NULL;

  // Actpos
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_AX_STR "%d." ECMC_ASYN_ENC_ACT_POS_NAME "%d",
                       data_->status_.axisId,
                       localIndex);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to generate %s; buffer too small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      ECMC_AX_STR "%d." ECMC_ASYN_ENC_ACT_POS_NAME "%d",
      ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL);
    return ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL;
  }

  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamFloat64,
                                                getActPosPtr(),
                                                8,
                                                ECMC_EC_F64,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to create default parameter for %s.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  encPosAct_ = paramTemp;

  // Actvel
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_AX_STR "%d." ECMC_ASYN_ENC_ACT_VEL_NAME "%d",
                       data_->status_.axisId,
                       localIndex);


  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to generate %s; buffer too small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      ECMC_AX_STR "%d." ECMC_ASYN_ENC_ACT_VEL_NAME "%d",
      ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL);
    return ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL;
  }

  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamFloat64,
                                                getActVelPtr(),
                                                8,
                                                ECMC_EC_F64,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to create default parameter for %s.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }

  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  encVelAct_ = paramTemp;


  // Error ID
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_AX_STR "%d." ECMC_ASYN_ENC_ERR_ID_NAME "%d",
                       data_->status_.axisId,
                       localIndex);


  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to generate %s; buffer too small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      ECMC_AX_STR "%d." ECMC_ASYN_ENC_ERR_ID_NAME "%d",
      ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL);
    return ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL;
  }

  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t*)&encLocalErrorId_,
                                                4,
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to create default parameter for %s.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }

  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  encErrId_ = paramTemp;
  int error = createAsynParam("enc.status", asynParamInt32, ECMC_EC_U32,
                              reinterpret_cast<uint8_t*>(&statusWord_), sizeof(statusWord_),
                              &statusWordParam_);
  if (error) return error;
  // One shared control parameter per encoder, including those without a probe.
  error = createAsynParam("enc.control",
                         asynParamUInt32Digital,
                         ECMC_EC_U32,
                         reinterpret_cast<uint8_t*>(&encoderControlWord_),
                         sizeof(encoderControlWord_),
                         &encoderControlWordParam_);
  if (error) return error;
  encoderControlWordParam_->setAllowWriteToEcmc(true);
  encoderControlWordParam_->setExeCmdFunctPtr(asynWriteEncoderControl, this);

  return 0;
}

int ecmcEncoder::createTouchProbeAsynParams() {
  if (touchProbeAsynParamsCreated_) {
    return 0;
  }
  if (asynPortDriver_ == NULL) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Axis[%d]: AsynPortDriver object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           data_->status_.axisId,
           ERROR_AXIS_ASYN_PORT_OBJ_NULL);
    return ERROR_AXIS_ASYN_PORT_OBJ_NULL;
  }

  int error = 0;
  error = createAsynParam("enc.touchprobe.valid",
                                    asynParamInt32,
                                    ECMC_EC_S32,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynValid_),
                                    sizeof(touchProbeAsynValid_),
                                    &touchProbeAsynValidParam_);
  if (error) return error;
  error = createAsynParam("enc.touchprobe.sequence",
                                    asynParamInt64,
                                    ECMC_EC_U64,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynSequence_),
                                    sizeof(touchProbeAsynSequence_),
                                    &touchProbeAsynSequenceParam_);
  if (error) return error;
  error = createAsynParam("enc.touchprobe.position",
                                    asynParamFloat64,
                                    ECMC_EC_F64,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynPosition_),
                                    sizeof(touchProbeAsynPosition_),
                                    &touchProbeAsynPositionParam_);
  if (error) return error;
  error = createAsynParam("enc.touchprobe.timestampvalid",
                                    asynParamInt32,
                                    ECMC_EC_S32,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynTimestampValid_),
                                    sizeof(touchProbeAsynTimestampValid_),
                                    &touchProbeAsynTimestampValidParam_);
  if (error) return error;
  error = createAsynParam("enc.touchprobe.timestampraw",
                                    asynParamInt64,
                                    ECMC_EC_U64,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynTimestampRaw_),
                                    sizeof(touchProbeAsynTimestampRaw_),
                                    &touchProbeAsynTimestampRawParam_);
  if (error) return error;
  error = createAsynParam("enc.touchprobe.eventtimens",
                                    asynParamInt64,
                                    ECMC_EC_U64,
                                    reinterpret_cast<uint8_t*>(
                                      &touchProbeAsynEventTimeNs_),
                                    sizeof(touchProbeAsynEventTimeNs_),
                                    &touchProbeAsynEventTimeParam_);
  if (error) return error;
  touchProbeAsynParamsCreated_ = true;
  refreshTouchProbeAsyn(0, true);
  return 0;
}

int ecmcEncoder::createAsynParam(
  const char *name,
  asynParamType asynType,
  ecmcEcDataType ecmcType,
  uint8_t *data,
  size_t bytes,
  ecmcAsynDataItem **asynParamOut) {
  const int localIndex = index_ + 1;
  char buffer[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  const int charCount = snprintf(buffer,
                                 sizeof(buffer),
                                 ECMC_AX_STR "%d.%s%d",
                                 data_->status_.axisId,
                                 name,
                                 localIndex);
  if (charCount >= static_cast<int>(sizeof(buffer)) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to generate %s; buffer too small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      name,
      ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL);
    return ERROR_AXIS_ASYN_PRINT_TO_BUFFER_FAIL;
  }
  ecmcAsynDataItem *param = asynPortDriver_->addNewAvailParam(buffer,
                                                              asynType,
                                                              data,
                                                              bytes,
                                                              ecmcType,
                                                              0);
  if (!param) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Axis[%d]: Failed to create default parameter for %s.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      data_->status_.axisId,
      buffer);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  param->setAllowWriteToEcmc(false);
  param->refreshParam(1);
  *asynParamOut = param;
  return 0;
}

void ecmcEncoder::updateControlWord() {
  const bool enabled = touchProbeFunctEnabled_ ?
    touchProbeControlEnabled_ && !touchProbeControlDisablePending_ :
    encLatchControlEnabled_ && !encLatchControlDisablePending_;
  const bool armed = touchProbeFunctEnabled_ ? touchProbeArm_ : encLatchArm_;
  encoderControlWord_ = (enabled ? TOUCH_PROBE_ENABLE : 0u) |
                        (armed ? TOUCH_PROBE_ARM : 0u) |
                        (touchProbeAutoRearm_ ? TOUCH_PROBE_AUTO_REARM : 0u) |
                        (powerControl_ ? POWER_FORCE_ON : 0u);
}

asynStatus ecmcEncoder::encoderAsynWriteControl(void *data,
                                               size_t bytes,
                                               asynParamType asynParType) {
  if (!data || bytes != sizeof(uint32_t) ||
      asynParType != asynParamUInt32Digital ||
      data_->control_.controlWord_.blockCom) {
    return asynError;
  }
  uint32_t control = 0;
  memcpy(&control, data, sizeof(control));
  const uint32_t probeBits = TOUCH_PROBE_ENABLE | TOUCH_PROBE_ARM | TOUCH_PROBE_AUTO_REARM;
  const uint32_t supported = probeBits | POWER_FORCE_ON;
  if (control & ~supported ||
      ((control & probeBits) && !touchProbeFunctEnabled_ && !encLatchFunctEnabled_)) {
    return asynError;
  }
  const int forceOn = (control & POWER_FORCE_ON) != 0;
  if (forceOn != powerControl_ && setPowerControl(forceOn)) return asynError;
  const bool enable = (control & TOUCH_PROBE_ENABLE) != 0;
  // Clearing enable always disarms, even when the masked write preserves arm.
  const bool arm = enable && (control & TOUCH_PROBE_ARM);
  setTouchProbeAutoRearm((control & TOUCH_PROBE_AUTO_REARM) != 0);
  if (touchProbeFunctEnabled_) {
    setTouchProbeControlEnabled(enable);
    setArmTouchProbe(arm);
  } else if (encLatchFunctEnabled_) {
    setLatchControlEnabled(enable);
    setArmLatch(arm);
  }
  updateControlWord();
  return asynSuccess;
}

void ecmcEncoder::refreshTouchProbeAsyn(uint64_t nearbyDcTimeNs, bool force) {
  if (!touchProbeAsynParamsCreated_) {
    return;
  }
  const ecmcEcTimedValue<double> result =
    getTouchProbeTimedValue(nearbyDcTimeNs);
  touchProbeAsynValid_ = result.valid ? 1 : 0;
  touchProbeAsynSequence_ = result.sequence;
  touchProbeAsynPosition_ = result.value;
  touchProbeAsynTimestampValid_ = touchProbeFunctEnabled_ ?
    (touchProbeTimestampValid_ ? 1 : 0) :
    (encLatchTimestampValid_ ? 1 : 0);
  touchProbeAsynTimestampRaw_ = getTouchProbeTimestampRaw();
  touchProbeAsynEventTimeNs_ = result.eventTimeNs;
  updateControlWord();

  touchProbeAsynValidParam_->refreshParamRT(force);
  touchProbeAsynSequenceParam_->refreshParamRT(force);
  touchProbeAsynPositionParam_->refreshParamRT(force);
  touchProbeAsynTimestampValidParam_->refreshParamRT(force);
  touchProbeAsynTimestampRawParam_->refreshParamRT(force);
  touchProbeAsynEventTimeParam_->refreshParamRT(force);
  encoderControlWordParam_->refreshParamRT(force);
}

void ecmcEncoder::setMaxPosDiffToPrimEnc(double distance) {
  maxPosDiffToPrimEnc_ = std::abs(distance);
  data_->encoderDiffConfigChanged_ = true;
}

double ecmcEncoder::getMaxPosDiffToPrimEnc() {
  return maxPosDiffToPrimEnc_;
}

int ecmcEncoder::setInvHwReady(int invert) {
  hwReadyInvert_ = invert > 0;
  return 0;
}

// Cfgs for homing for this type of encoder
int ecmcEncoder::getHomeParamsValid() {
  return homeParamsValid_;
}

void ecmcEncoder::setHomeVelTowardsCam(double vel) {
  homeVelTowardsCam_ = vel;
}

double ecmcEncoder::getHomeVelTowardsCam() {
  return homeVelTowardsCam_;
}

void ecmcEncoder::setHomeVelOffCam(double vel) {
  homeVelOffCam_ = vel;
}

double ecmcEncoder::getHomeVelOffCam() {
  return homeVelOffCam_;
}

void ecmcEncoder::setHomePosition(double pos) {
  homePosition_ = pos;
}

double ecmcEncoder::getHomePosition() {
  return homePosition_;
}

void ecmcEncoder::setHomePostMoveTargetPosition(double targetPos) {
  homePostMoveTargetPos_ = targetPos;
}

double ecmcEncoder::getHomePostMoveTargetPosition() {
  return homePostMoveTargetPos_;
}

void ecmcEncoder::setHomePostMoveEnable(int enable) {
  homeEnablePostMove_ = enable;
}

int ecmcEncoder::getHomePostMoveEnable() {
  return homeEnablePostMove_;
}

void ecmcEncoder::setHomeSeqId(int seqid) {
  homeSeqId_       = seqid;
  homeParamsValid_ = 1;  // must set a sequence to be valid
}

int ecmcEncoder::getHomeSeqId() {
  return homeSeqId_;
}

void ecmcEncoder::setHomeAcc(double acc) {
  homeAcc_ = acc;
}

double ecmcEncoder::getHomeAcc() {
  return homeAcc_;
}

void ecmcEncoder::setHomeDec(double dec) {
  homeDec_ = dec;
}

double ecmcEncoder::getHomeDec() {
  return homeDec_;
}

int ecmcEncoder::setHomeExtTrigg(bool val) {
  // write trigg external homing
  if (hwTriggedHomingEnabled_) {
    int errorCode =
      writeDataValue(ECMC_ENCODER_ENTRY_INDEX_TRIGG_HOME,
                        (uint64_t)val > 0);

    if (errorCode) {
      setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
  }

  return 0;
}

int ecmcEncoder::getHomeExtTriggStat() {
  if (!hwTriggedHomingEnabled_) {
    return 0;
  }

  uint64_t tempRaw = 0;
  int errorCode    = 0;

  // Actual position entry
  // Act position
  errorCode = readDataValue(ECMC_ENCODER_ENTRY_INDEX_STAT_HOME,
                               &tempRaw);

  if (errorCode != 0) {
    return -errorCode;
  }
  return tempRaw > 0;
}

int ecmcEncoder::getHomeExtTriggEnabled() {
  return hwTriggedHomingEnabled_;
}

int ecmcEncoder::loadLookupTable(const std::string& filename) {
  try {
    // Keep the old table owned until the replacement has loaded successfully.
    ecmcLookupTable<double, double> *replacement =
      new ecmcLookupTable<double, double>(filename);
    lookupTableEnable_ = 0;
    delete lookupTable_;
    lookupTable_ = replacement;
  }
  catch (int error) {
    lookupTableEnable_ = 0;
    return error;
  }
  // default, use the table if loaded
  lookupTableEnable_ = lookupTable_->getValidatedOK();
  return 0;
}

int  ecmcEncoder::setLookupTableEnable(bool enable) {
  if(enable) {
    if(lookupTableEnable_) { // Already enabled
      return 0;
    }
    if(!lookupTable_) {  // No lookup table
      lookupTableEnable_ = 0;
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Axis[%d]: Encoder[%d] lookup table is not loaded (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId,
        index_,
        ERROR_ENC_LOOKUP_TABLE_NOT_LOADED);
        return setErrorID(__FILE__,
                          __FUNCTION__,
                          __LINE__,
                          ERROR_ENC_LOOKUP_TABLE_NOT_LOADED);
    }

    if(!lookupTable_->getValidatedOK()) {
      lookupTableEnable_ = 0;
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Axis[%d]: Encoder[%d] lookup table is not valid (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        data_->status_.axisId,
        index_,
        ERROR_ENC_LOOKUP_TABLE_NOT_VALID);
        return setErrorID(__FILE__,
                          __FUNCTION__,
                          __LINE__,
                          ERROR_ENC_LOOKUP_TABLE_NOT_VALID);
    }
  }

  lookupTableEnable_ = enable;
  return 0;
}

int ecmcEncoder::getLookupTableEnable() {
  return lookupTableEnable_;
}

int ecmcEncoder::setLookupTableRange(double range) {
  lookupTableRange_ = range;
  return 0;
}

double ecmcEncoder::getLookupTableRange() {
  return lookupTableRange_;
}

int ecmcEncoder::setDelayCyclesAndEnable(double cycles, bool enable) {
  delayTimeS_      = cycles * sampleTimeMs_ / 1000;
  enableDelayTime_ = enable;
  delayCompStateValid_ = false;
  refreshDelayCompensationConstants();
  return 0;
}

void ecmcEncoder::refreshDelayCompensationConstants() {
  delayCompAbsScale_ = std::abs(scale_);
  delayCompMinTrustedVel_ = 0.0;
  delayCompMaxDistance_ = 0.0;
  if (delayCompAbsScale_ > 0.0) {
    delayCompMinTrustedVel_ = delayCompAbsScale_ * invSampleTime_ /
      static_cast<double>(enableVelocityFilter_ ? velocityFilter_->getFilterSize() : 1U);
    delayCompMaxDistance_ = delayCompAbsScale_ *
      std::max(1.0, std::ceil(getDelayCycles()));
  }
}

double ecmcEncoder::getDelayCycles() {
  if (sampleTimeMs_ <= 0) {
    return 0;
  }
  return delayTimeS_ * 1000.0 / sampleTimeMs_;
}

int ecmcEncoder::getDelayCompEnable() {
  return enableDelayTime_;
}

int ecmcEncoder::setLookupTableScale(double scale) {
  lookupTableScale_ = scale;
  return 0;
}

double ecmcEncoder::getLookupTableScale() {
  return lookupTableScale_;
}

int ecmcEncoder::setHomeLatchArmControlWord(uint64_t control, int bits) {
  encLatchControlBits_ = bits;
  encLatchControlWordArm_ = control;
  return 0;
}

int ecmcEncoder::setTouchProbeArmControlWord(uint64_t control, int bits) {
  touchProbeControlBits_ = bits;
  touchProbeControlWordArm_ = control;
  return createTouchProbeAsynParams();
}

int ecmcEncoder::setAllowOverUnderFlow(bool allow) {
  allowOverUnderFlow_ = allow;
  return 0;
}

bool ecmcEncoder::getSampleTiming(ecmcSignalTime &time) const {
  return readDataTime(ECMC_ENCODER_ENTRY_INDEX_ACTUAL_POSITION, time);
}
