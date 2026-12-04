/*
FILENAME... ecmcMotorRecordController.cpp
*/

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include <stdarg.h>

#include <iocsh.h>
#include <epicsExit.h>
#include <epicsThread.h>
#include <initHooks.h>
#include <dbAccess.h>
#include <dbStaticLib.h>
#include <dbLock.h>
#include <dbEvent.h>
#include <recGbl.h>
#include "motor.h"
#include <motorRecord.h>
#include <motorDevSup.h>
#include <asynEpicsUtils.h>

#include <epicsExport.h>
#include "ecmcMotorRecordAxis.h"
#include "ecmcMotorRecordController.h"
#include "ecmcGeneral.h"
#include "ecmcGlobalsExtern.h"
#include "ecmcMainThread.h"
#include "ecmcPVTController.h"
#include "ecmcPluginClient.h"
#include "ecmcRtLogger.h"

static const char *driverName = "ecmcMotorController";

#ifndef ASYN_TRACE_INFO
#define ASYN_TRACE_INFO      0x0040
#endif // ifndef ASYN_TRACE_INFO

extern asynUser *pPrintOutAsynUser;

#undef LOGERR
#undef LOGINFO
#define LOGERR(...) \
  ECMC_RT_LOG_MOTOR_CTRL_ERROR(-1, __VA_ARGS__)
#define LOGINFO(...) \
  ECMC_RT_LOG_MOTOR_CTRL_INFO(-1, __VA_ARGS__)

const char *modNamEMC = "ecmcMotorRecord:: ";

const static char *const strEcmcCreateControllerDef =
  "ecmcMotorRecordCreateController";
const static char *const strEcmcCreateAxisDef =
  "ecmcMotorRecordCreateAxis";

const static unsigned reportedFeatureBits =
  FEATURE_BITS_ECMC |
  FEATURE_BITS_V2;

namespace {
// Called with the motor record locked, immediately before delivering its first
// healthy status. Preserve other alarms; only discard stale startup COMM state.
void clearStartupCommunicationAlarm(motorRecord *record) {
  if (record->stat != COMM_ALARM && record->nsta != COMM_ALARM) {
    return;
  }
  if (record->nsta == COMM_ALARM) {
    record->nsta = record->stat == COMM_ALARM ? NO_ALARM : record->stat;
    record->nsev = record->stat == COMM_ALARM ? NO_ALARM : record->sevr;
  }
  const unsigned short events = recGblResetAlarms(record);
  if (events) {
    db_post_events(record, &record->val, events);
    db_post_events(record, &record->stat, DBE_VALUE | DBE_LOG | DBE_ALARM);
    db_post_events(record, &record->sevr, DBE_VALUE | DBE_LOG | DBE_ALARM);
  }
}

void motorRecordInitHook(initHookState state) {
  if (state != initHookAfterInitDevSup && state != initHookAfterIocRunning) {
    return;
  }
  DBENTRY entry;
  dbInitEntry(pdbbase, &entry);
  if (!dbFindRecordType(&entry, "motor")) {
    for (long result = dbFirstRecord(&entry); !result;
         result = dbNextRecord(&entry)) {
      DBADDR address;
      if (dbNameToAddr(dbGetRecordName(&entry), &address)) {
        continue;
      }
      auto *record = reinterpret_cast<motorRecord *>(address.precord);
      if (record->out.type != INST_IO) {
        continue;
      }
      asynUser *user = pasynManager->createAsynUser(NULL, NULL);
      char *port = NULL, *parameters = NULL;
      int axisNo = -1;
      if (pasynEpicsUtils->parseLink(user, &record->out, &port,
                                    &axisNo, &parameters) == asynSuccess) {
        auto *controller = findDerivedAsynPortDriver<ecmcMotorRecordController>(port);
        if (controller) {
          if (state == initHookAfterInitDevSup) {
            // Device support cannot obtain driver flags until position status
            // exists. Set EGU before init_record/autosave writes can divide by
            // MRES. This applies only to records linked to an ECMC motor port.
            record->mflg |= MF_DRIVER_USES_EGU;
          } else {
            // Both autosave passes and record initialization have finished.
            // Snapshot under record then
            // port lock (the normal device-support lock order), never from poll.
            dbScanLock(address.precord);
            controller->lock();
            auto *axis = controller->getAxis(axisNo);
            if (axis) {
              controller->bindStartupMotorRecord(axisNo, record);
              axis->bindMotorRecordCoordinates(record->off, record->dir);
              axis->captureRestoredSoftLimits(record->dllm, record->dhlm,
                                              record->mres);
            }
            controller->unlock();
            dbScanUnlock(address.precord);
          }
        }
      }
      pasynEpicsUtils->parseLinkFree(user, &port, &parameters);
      pasynManager->freeAsynUser(user);
    }
  }
  dbFinishEntry(&entry);
}

void setProfileMessage(char *buffer, size_t bufferSize, const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, bufferSize, format, args);
  va_end(args);
}
}

extern "C"
double ecmcMotorRecordgetNowTimeSecs(void) {
  epicsTimeStamp nowTime;

  epicsTimeGetCurrent(&nowTime);
  return nowTime.secPastEpoch + (nowTime.nsec * 0.000000001);
}

extern "C" const char* errStringFromErrId(int nErrorId) {
  switch (nErrorId) {
  case 0x4221:
    return "Velo not allowed";

  case 0x4223:
    return "Axis positioning enable";

  case 0x4450:
  case 0x4451:
    return "Follow error";

  case 0x4260:
    return "Amplifier off";

  case 0x4263:
    return "Is still proc";

  case 0x42A0:
    return "Consequ Err";

  case 0x4460:
    return "Low soft limit";

  case 0x4461:
    return "High soft limit";

  case 0x4462:
    return "Min position";

  case 0x4463:
    return "Max position";

  case 0x4464:
    return "HW fault";

  case 0x4550:
    return "Follow err pos";

  case 0x4551:
    return "Follow err vel";

  case 0x4650:
    return "Drv HW not rdy";

  case 0x4655:
    return "Inv IO data";

  case 0x4B09:
    return "Axis not ready";

  case 0x4B0A:
    return "Homing failed";

  default:
    return "";
  }
}

extern "C" const char* ecmcMotorRecordstrStatus(asynStatus status) {
  switch ((int)status) {
  case asynSuccess:             return "asynSuccess";

  case asynTimeout:             return "asynTimeout";

  case asynOverflow:            return "asynOverflow";

  case asynError:               return "asynError";

  case asynDisconnected:        return "asynDisconnected";

  case asynDisabled:            return "asynDisabled";

  case asynParamAlreadyExists:  return "asynParamAlreadyExists";

  case asynParamNotFound:       return "asynParamNotFound";

  case asynParamWrongType:      return "asynParamWrongType";

  case asynParamBadIndex:       return "asynParamBadIndex";

  case asynParamUndefined:      return "asynParamUndefined";

  default: return "??";
  }
}

/** Creates a new ecmcMotorRecordController object.
  * \param[in] portName          The name of the asyn port that will be created for this driver
  * \param[in] MotorPortName     The name of the drvAsynSerialPort that was created previously to connect to the ecmcMotorRecord controller
  * \param[in] numAxes           The number of axes that this controller supports
  * \param[in] movingPollPeriod  The time between polls when any axis is moving
  * \param[in] idlePollPeriod    The time between polls when no axis is moving
  */
ecmcMotorRecordController::ecmcMotorRecordController(const char *portName,
                                                     const char *MotorPortName,

                                                     // Not needed..
                                                     int         numAxes,
                                                     double      movingPollPeriod,
                                                     double      idlePollPeriod,
                                                     const char *optionStr)
  :  asynMotorController(portName, ECMC_MAX_AXES, NUM_VIRTUAL_MOTOR_PARAMS,
                         0, // No additional interfaces beyond those in base class
                         0, // No additional callback interfaces beyond those in base class
                         ASYN_CANBLOCK | ASYN_MULTIDEVICE,
                         1, // autoconnect
                         0, 0) { // Default priority and stack size
  /* Controller */
  memset(&ctrlLocal, 0, sizeof(ctrlLocal));
  createParam("STARTUP_COMMANDS_HELD", asynParamInt32, &startupCommandsHeld_);
  createParam("STARTUP_HOLD_REASON", asynParamOctet, &startupHoldReason_);
  createParam("STARTUP_SHARED_COMMANDS_HELD", asynParamInt32, &startupSharedCommandsHeld_);
  createParam("STARTUP_SHARED_BLOCKING_AXIS", asynParamInt32, &startupSharedBlockingAxis_);
  createParam("STARTUP_BLOCKING_AXIS", asynParamInt32, &startupBlockingAxis_);
  createParam("STARTUP_BLOCKING_GROUP", asynParamInt32, &startupBlockingGroup_);
  createParam("STARTUP_MOTOR_READY", asynParamInt32, &startupMotorReady_);
  createParam("STARTUP_LIMITS_READY", asynParamInt32, &startupLimitsReady_);
  createParam("STARTUP_RESTORE_STATUS", asynParamOctet, &startupRestoreStatus_);
  memset(startupMotorRecords_, 0, sizeof(startupMotorRecords_));
  memset(startupCommRecoveryDone_, 0, sizeof(startupCommRecoveryDone_));
  static const int hookRegistered = initHookRegister(motorRecordInitHook);
  (void)hookRegistered;
  profileMessage_[0] = '\0';
  pAxes_ = (ecmcMotorRecordAxis **)(asynMotorController::pAxes_);
  ctrlLocal.movingPollPeriod = movingPollPeriod;
  ctrlLocal.idlePollPeriod   = idlePollPeriod;
  ctrlLocal.oldStatus        = asynDisconnected;
  features_                  = FEATURE_BITS_V2 | FEATURE_BITS_ECMC;
  profileInitialized_        = 0;
  profileTimeArraySize_      = 0;
  profileBuilt_              = 0;  
  pvtController_             = NULL;
  profileInProgress_         = false;
#ifndef motorMessageTextString
  createParam("MOTOR_MESSAGE_TEXT",
              asynParamOctet,
              &ecmcMotorRecordMCUErrMsg_);
#else // ifndef motorMessageTextString
  createParam(ecmcMotorRecordMCUErrMsgString,
              asynParamOctet,
              &ecmcMotorRecordMCUErrMsg_);
#endif // ifndef motorMessageTextString
  createParam("MOTOR_ILOCK_TEXT",
              asynParamOctet,
              &ecmcMotorRecordIlockMsg_);
  createParam("MOTOR_ILOCK_SHORT_TEXT",
              asynParamOctet,
              &ecmcMotorRecordIlockShortMsg_);
  createParam(ecmcMotorRecordDbgStrToMcuString,
              asynParamOctet,
              &ecmcMotorRecordDbgStrToMcu_);
  createParam(ecmcMotorRecordDbgStrToLogString,
              asynParamOctet,
              &ecmcMotorRecordDbgStrToLog_);

  /* Per axis */
  createParam(ecmcMotorRecordErrString,
              asynParamInt32,
              &ecmcMotorRecordErr_);
  createParam(ecmcMotorRecordErrIdString,
              asynParamInt32,
              &ecmcMotorRecordErrId_);

  createParam(ecmcMotorRecordEnc_ActString,
              asynParamFloat64,
              &ecmcMotorRecordEncAct_);
  createParam(ecmcMotorRecordHomProcString,
              asynParamInt32,
              &ecmcMotorRecordHomProc_);
  createParam(ecmcMotorRecordHomPosString,
              asynParamFloat64,
              &ecmcMotorRecordHomPos_);
  createParam(ecmcMotorRecordStatusCodeString,
              asynParamInt32,
              &ecmcMotorRecordStatusCode_);
  createParam(ecmcMotorRecordStatusBitsString,
              asynParamInt32,
              &ecmcMotorRecordStatusBits_);
  createParam(ecmcMotorRecordHomProc_RBString,
              asynParamInt32,
              &ecmcMotorRecordHomProc_RB_);
  createParam(ecmcMotorRecordHomPos_RBString,
              asynParamFloat64,
              &ecmcMotorRecordHomPos_RB_);
  createParam(ecmcMotorRecordVelToHomString,
              asynParamFloat64,
              &ecmcMotorRecordVelToHom_);
  createParam(ecmcMotorRecordVelFrmHomString,
              asynParamFloat64,
              &ecmcMotorRecordVelFrmHom_);
  createParam(ecmcMotorRecordAccHomString,
              asynParamFloat64,
              &ecmcMotorRecordAccHom_);
  createParam(ecmcMotorRecordHomUseHVELString,
              asynParamInt32,
              &ecmcMotorRecordHomUseHVEL_);
  createParam(ecmcMotorRecordErrRstString,
              asynParamInt32,
              &ecmcMotorRecordErrRst_);
  createParam(ecmcMotorRecordVelActString,
              asynParamFloat64,
              &ecmcMotorRecordVelAct_);
  createParam(ecmcMotorRecordVel_RBString,
              asynParamFloat64,
              &ecmcMotorRecordVel_RB_);
  createParam(ecmcMotorRecordAcc_RBString,
              asynParamFloat64,
              &ecmcMotorRecordAcc_RB_);
  createParam(ecmcMotorRecordaux0_String,
              asynParamOctet,
              &ecmcMotorRecordaux0_);
  createParam(ecmcMotorRecordaux1_String,
              asynParamOctet,
              &ecmcMotorRecordaux1_);
  createParam(ecmcMotorRecordaux2_String,
              asynParamOctet,
              &ecmcMotorRecordaux2_);
  createParam(ecmcMotorRecordaux3_String,
              asynParamOctet,
              &ecmcMotorRecordaux3_);
  createParam(ecmcMotorRecordaux4_String,
              asynParamOctet,
              &ecmcMotorRecordaux4_);
  createParam(ecmcMotorRecordaux5_String,
              asynParamOctet,
              &ecmcMotorRecordaux5_);
  createParam(ecmcMotorRecordaux6_String,
              asynParamOctet,
              &ecmcMotorRecordaux6_);
  createParam(ecmcMotorRecordaux7_String,
              asynParamOctet,
              &ecmcMotorRecordaux7_);
  createParam(ecmcMotorRecordreason24_String,
              asynParamOctet,
              &ecmcMotorRecordreason24_);
  createParam(ecmcMotorRecordreason25_String,
              asynParamOctet,
              &ecmcMotorRecordreason25_);
  createParam(ecmcMotorRecordreason26_String,
              asynParamOctet,
              &ecmcMotorRecordreason26_);
  createParam(ecmcMotorRecordreason27_String,
              asynParamOctet,
              &ecmcMotorRecordreason27_);
  createParam(ecmcMotorRecordCfgVELO_String,
              asynParamFloat64,
              &ecmcMotorRecordCfgVELO_);
  createParam(ecmcMotorRecordCfgVMAX_String,
              asynParamFloat64,
              &ecmcMotorRecordCfgVMAX_);
  createParam(ecmcMotorRecordCfgJVEL_String,
              asynParamFloat64,
              &ecmcMotorRecordCfgJVEL_);
  createParam(ecmcMotorRecordCfgACCS_String,
              asynParamFloat64,
              &ecmcMotorRecordCfgACCS_);
  createParam(ecmcMotorRecordCfgDHLMString,
              asynParamFloat64,
              &ecmcMotorRecordCfgDHLM_);
  createParam(ecmcMotorRecordCfgDLLMString,
              asynParamFloat64,
              &ecmcMotorRecordCfgDLLM_);
  createParam(ecmcMotorRecordCfgDHLM_EnString,
              asynParamInt32,
              &ecmcMotorRecordCfgDHLM_En_);
  createParam(ecmcMotorRecordCfgDLLM_EnString,
              asynParamInt32,
              &ecmcMotorRecordCfgDLLM_En_);

  createParam(ecmcMotorRecordCfgSREV_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgSREV_RB_);
  createParam(ecmcMotorRecordCfgUREV_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgUREV_RB_);
  createParam(ecmcMotorRecordCfgPMIN_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgPMIN_RB_);
  createParam(ecmcMotorRecordCfgPMAX_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgPMAX_RB_);
  createParam(ecmcMotorRecordCfgSPDB_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgSPDB_RB_);
  createParam(ecmcMotorRecordCfgRDBD_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgRDBD_RB_);
  createParam(ecmcMotorRecordCfgRDBD_Tim_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgRDBD_Tim_RB_);
  createParam(ecmcMotorRecordCfgRDBD_En_RBString,
              asynParamInt32,
              &ecmcMotorRecordCfgRDBD_En_RB_);
  createParam(ecmcMotorRecordCfgPOSLAG_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgPOSLAG_RB_);
  createParam(ecmcMotorRecordCfgPOSLAG_Tim_RBString,
              asynParamFloat64,
              &ecmcMotorRecordCfgPOSLAG_Tim_RB_);
  createParam(ecmcMotorRecordCfgPOSLAG_En_RBString,
              asynParamInt32,
              &ecmcMotorRecordCfgPOSLAG_En_RB_);

  createParam(ecmcMotorRecordCfgDESC_RBString,
              asynParamOctet,
              &ecmcMotorRecordCfgDESC_RB_);
  createParam(ecmcMotorRecordCfgEGU_RBString,
              asynParamOctet,
              &ecmcMotorRecordCfgEGU_RB_);

  createParam(ecmcMotorRecordTRIGG_STOPString,
              asynParamInt32,
              &ecmcMotorRecordTRIGG_STOPP_);

  createParam(ecmcMotorRecordTRIGGDISABLEString,
              asynParamInt32,
              &ecmcMotorRecordTRIGG_DISABLE_);
  
  createParam(ecmcMotorRecordTRIGGSYNCString,
              asynParamInt32,
              &ecmcMotorRecordTRIGG_SYNC_);

              

#ifdef CREATE_MOTOR_REC_RESOLUTION

  /* Latest asynMotorController does this, but not the version in 6.81 (or 6.9x) */
  createParam(motorRecResolutionString, asynParamFloat64,
              &motorRecResolution_);
  createParam(motorRecDirectionString,  asynParamInt32,   &motorRecDirection_);
  createParam(motorRecOffsetString,     asynParamFloat64, &motorRecOffset_);
#endif // ifdef CREATE_MOTOR_REC_RESOLUTION

  setIntegerParam(profileCurrentPoint_, 0);
  setIntegerParam(profileActualPulses_, 0);
  setIntegerParam(profileNumReadbacks_, 0);
  
  callParamCallbacks();
  startPoller(movingPollPeriod, idlePollPeriod, 2);

}

ecmcMotorRecordController::~ecmcMotorRecordController() {}

/** Creates a new ecmcMotorRecordController object.
  * Configuration command, called directly or from iocsh
  * \param[in] portName          The name of the asyn port that will be created for this driver
  * \param[in] MotorPortName     Obsolete.. Not used kept to keep same syntax. The name of the drvAsynIPPPort that was created previously to connect to the ecmcMotorRecord controller
  * \param[in] numAxes           The number of axes that this controller supports (0 is not used)
  * \param[in] movingPollPeriod  The time in ms between polls when any axis is moving
  * \param[in] idlePollPeriod    The time in ms between polls when no axis is moving
  */
extern "C" int ecmcMotorRecordCreateController(const char *portName,
                                               const char *MotorPortName,
                                               int         numAxes,
                                               int         movingPollPeriod,
                                               int         idlePollPeriod,
                                               const char *optionStr) {
  if (!portName || !MotorPortName || !movingPollPeriod || !idlePollPeriod) {
    printf("\n");
    printf(
      "Iocsh command to create a model 3 asyn motor record driver for use with ECMC.\n");
    printf(
      "Creates an ecmcMotorRecordController object (derived from asynMotorController).\n");
    printf("\n");
    printf("ecmcMotorRecordCreateController(\n");
    printf(
      "    portName         : Asyn port name for this motor record driver.                        : \"ECMC_ASYN_MOTOR_PORT\"\n");
    printf(
      "    MotorPortName    : Obsolete. Not used. Kept to keep syntax same as EthercatMC module.  : \"NOT_USED\"\n");
    printf(
      "    numAxes          : Obsolete. Not used. Kept to keep syntax same as EthercatMC module.  : \"0\"\n");
    printf("                       numAxes already defined in ecmc to %d\n",
           ECMC_MAX_AXES);
    printf(
      "    movingPollPeriod : Scan period rate of motor record status update when axis is moving. : \"200\" (unit [ms])\n");
    printf(
      "    idlePollPeriod   : Scan rate of motor record status update when moving.                : \"1000\" (unit [ms])\n");
    printf(
      "    optionStr        : Currently Not used. Optional options string.                        : \"\" \n");
    printf(")\n");
    printf("Example:\n");
    printf(
      "ecmcMotorRecordCreateController(\"ECMC_ASYN_MOTOR_PORT\",\"NOT_USED\",0,0.2,1.0,\"\")\n");
    printf("\n");
    return asynError;
  }

  if (asynPortMotorRecord) {
    LOGERR("%s/%s:%d: ERROR: ecmcMotorRecordController is already initialized; ECMC only supports one motor record controller.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  asynPortMotorRecord = new ecmcMotorRecordController(portName,
                                                      MotorPortName,
                                                      numAxes + 1,
                                                      movingPollPeriod / 1000.0,
                                                      idlePollPeriod / 1000.0,
                                                      optionStr);
  return asynSuccess;
}

asynStatus ecmcMotorRecordController::setMCUErrMsg(const char *value) {
  asynStatus status = setStringParam(ecmcMotorRecordMCUErrMsg_, value);

  if (!status) status = callParamCallbacks();
  return status;
}

//void ecmcMotorRecordController::udateMotorLimitsRO(int axisNo) {
//  double fValueHigh = 0.0, fValueLow = 0.0;
//  int    enabledHigh = 0, enabledLow = 0;

//  /* When the integer parameter is undefined, 0 is returned,
//     same as not enabled */
//  getIntegerParam(axisNo, ecmcMotorRecordCfgDHLM_En_, &enabledHigh);
//  getIntegerParam(axisNo, ecmcMotorRecordCfgDLLM_En_, &enabledLow);

//  if (enabledHigh && enabledLow) {
//    asynStatus status1, status2;
//    status1 = getDoubleParam(axisNo, ecmcMotorRecordCfgDHLM_, &fValueHigh);
//    status2 = getDoubleParam(axisNo, ecmcMotorRecordCfgDLLM_, &fValueLow);

//    if (status1 || status2) {
//      udateMotorLimitsRO(axisNo, 0, 0.0, 0.0);
//      return;
//    }
//  }
//  udateMotorLimitsRO(axisNo, enabledHigh && enabledLow, fValueHigh, fValueLow);
//}

// void ecmcMotorRecordController::udateMotorLimitsRO(int    axisNo,
//                                                   int    enabledHighAndLow,
//                                                   double fValueHigh,
//                                                   double fValueLow) {
////#ifdef motorHighLimitROString
////  static const double fABSMIN = -3.0e+38;
//  static const double fABSMAX =  3.0e+38;
//  int valid                   = 1;

//  if ((fValueLow >= fValueHigh) ||
//      (fValueLow <= fABSMIN) || (fValueHigh >= fABSMAX)) {
 //   /* Any limit not active or out of range: set everything to 0 */
 //   valid = 0;
 // }

//  if (!enabledHighAndLow || !valid) {
//    /* Any limit not active or out of range: set everything to 0 */
//    fValueHigh = fValueLow  = 0.0;
//  }
//  asynMotorAxis *pAxis = getAxis(axisNo);

//  if (pAxis) {
//    double oldValueHigh, oldValueLow;
//    getDoubleParam(axisNo, motorHighLimitRO_, &oldValueHigh);
//    getDoubleParam(axisNo, motorLowLimitRO_,  &oldValueLow);

//    if ((fValueHigh != oldValueHigh) || (fValueLow != oldValueLow)) {
//      asynPrint(pPrintOutAsynUser,
//                ASYN_TRACE_INFO,
//                "%sudateMotorLimitsRO(%d) enabledHighAndLow=%d valid=%d fValueHigh=%g fValueLow=%g\n",
//                modNamEMC,
//                axisNo,
//                enabledHighAndLow,
//                valid,
//                fValueHigh,
//                fValueLow);
//    }

//    /* We need the overload function from asynMotorAxis to
//       let the values ripple into the motorRecord */
//    pAxis->setDoubleParam(motorHighLimitRO_, fValueHigh);
//    pAxis->setDoubleParam(motorLowLimitRO_,  fValueLow);
//    pAxis->callParamCallbacks();
//  }
//#else // ifdef motorHighLimitROString
//  (void)axisNo;
//  (void)enabledHighAndLow;
//  (void)fValueHigh;
//  (void)fValueLow;
//#endif // ifdef motorHighLimitROString
//}

// Seems not to be used!!!
void ecmcMotorRecordController::handleStatusChange(asynStatus status) {
  if (status != ctrlLocal.oldStatus) {
    asynPrint(pPrintOutAsynUser,
              ASYN_TRACE_INFO,
              "%soldStatus=%s (%d) status=%s (%d)\n",
              modNamEMC,
              ecmcMotorRecordstrStatus(ctrlLocal.oldStatus),
              (int)ctrlLocal.oldStatus,
              ecmcMotorRecordstrStatus(status),
              (int)status);

    if (status) {
      /* Connected -> Disconnected */
      int i;
      ctrlLocal.initialPollDone = 0;

      /* Keep bits that are specified via options,
         clear bits that are fetched from the controller */
      features_ &= ~reportedFeatureBits;
      setMCUErrMsg("MCU Disconnected");

      for (i = 0; i < numAxes_; i++) {
        asynMotorAxis *pAxis = getAxis(i);

        if (!pAxis) continue;
        pAxis->setIntegerParam(motorStatusCommsError_, 1);
        pAxis->callParamCallbacks();
      }
    } else {
      /* Disconnected -> Connected */
      setMCUErrMsg("MCU Cconnected");
    }
    ctrlLocal.oldStatus = status;
  }
}

void ecmcMotorRecordController::bindStartupMotorRecord(int axisNo,
                                                     motorRecord *record) {
  if (axisNo >= 0 && axisNo < ECMC_MAX_AXES) {
    startupMotorRecords_[axisNo] = record;
    auto *axis = getAxis(axisNo);
    if (record && axis) {
      axis->drvlocal.ecmcAxis->setMotorRecordStartupReady(false);
    }
  }
}

asynStatus ecmcMotorRecordController::doCallbacksGenericPointer(void *pointer,
                                                              int reason,
                                                              int addr) {
  if (reason != motorStatus_ || addr < 0 || addr >= ECMC_MAX_AXES ||
      !startupMotorRecords_[addr] ||
      !ecmcIocRunning() || !pointer) {
    return asynMotorController::doCallbacksGenericPointer(pointer, reason, addr);
  }

  const auto *sample = static_cast<const MotorStatus *>(pointer);
  msta_field status;
  status.All = sample->status;
  asynStatus paramStatus = asynError;
  auto *axis = getAxis(addr);
  if (axis && startupCommRecoveryDone_[addr] &&
      axis->drvlocal.ecmcAxis->getMotorRecordStartupReady()) {
    return asynMotorController::doCallbacksGenericPointer(pointer, reason, addr);
  }
  if (!axis || !sample->positionWritten || !isfinite(sample->position) ||
      status.Bits.CNTRL_COMM_ERR ||
      getParamStatus(addr, reason, &paramStatus) != asynSuccess ||
      paramStatus != asynSuccess) {
    return asynMotorController::doCallbacksGenericPointer(pointer, reason, addr);
  }

  // The base generic-pointer dispatcher synchronously calls devMotorAsyn,
  // which takes this same record lock. Hold it across alarm recovery and that
  // callback so record processing cannot intervene before the restore request.
  auto *record = startupMotorRecords_[addr];
  dbScanLock(reinterpret_cast<dbCommon *>(record));
  // Recheck communication and native initialization under the existing lock.
  // Operational faults (including PLC-driven limits) must not prevent startup:
  // the PLC needed to resolve them may itself be held by the startup gate.
  if (ecmcRTMutex) epicsMutexLock(ecmcRTMutex);
  auto *nativeAxis = axis->drvlocal.ecmcAxis;
  const bool startupCommunicationReady = nativeAxis->getRealTimeStarted() &&
                                         !nativeAxis->getInStartupPhase() &&
                                         !nativeAxis->getBlockCom();
  if (ecmcRTMutex) epicsMutexUnlock(ecmcRTMutex);
  if (startupCommunicationReady && !record->pact && !startupCommRecoveryDone_[addr]) {
    startupCommRecoveryDone_[addr] = true;
    clearStartupCommunicationAlarm(record);
  }
  const asynStatus result =
    asynMotorController::doCallbacksGenericPointer(pointer, reason, addr);
  // The motor callback may only have queued LOAD_POS. Wait for its completion,
  // normal record processing and a post-command RT sample before releasing RT
  // motion producers. Never inspect motor's private save/restore structures.
  if (startupCommunicationReady && result == asynSuccess && startupCommRecoveryDone_[addr] &&
      !record->pact && record->mip == MIP_DONE && record->dmov && !record->movn &&
      record->stat != COMM_ALARM && record->nsta != COMM_ALARM &&
      axis->updateFirstPollDone_ && !axis->waitingForStatusAfterCommand_) {
    nativeAxis->setMotorRecordStartupReady(true);
  }
  dbScanUnlock(reinterpret_cast<dbCommon *>(record));
  return result;
}

asynStatus ecmcMotorRecordController::poll(void) {
  asynStatus status = asynSuccess;

  asynPrint(pPrintOutAsynUser, ASYN_TRACE_FLOW,
            "%spoll ctrlLocal.initialPollDone=%d\n",
            modNamEMC, ctrlLocal.initialPollDone);

  if (!features_) {
    features_ = FEATURE_BITS_V2 | FEATURE_BITS_ECMC; // getFeatures();

    ctrlLocal.initialPollDone = 1;
  }

  // read ecmc controller data
  readEcmcControllerStatus();

  profilePoll();
  
  return status;
}

void ecmcMotorRecordController::readEcmcControllerStatus(){
  
  if (ecmcRTMutex)epicsMutexLock(ecmcRTMutex);
  
  if(pvtController_) {
    ctrlLocal.pvtErrorId = pvtController_->getErrorID();
    ctrlLocal.pvtCurrentTriggerId = pvtController_->getCurrentTriggerId();
  }
  ctrlLocal.errorId = controllerError;  // global variable

  if (ecmcRTMutex)epicsMutexUnlock(ecmcRTMutex);
}

void ecmcMotorRecordController::profilePoll() {

  if(profileInProgress_ && ctrlLocal.pvtErrorId)  {    
    abortProfile();
    setProfileInProgress(false);
  }
  
  int state = PROFILE_EXECUTE_DONE;
  getIntegerParam(profileExecuteState_, &state);
  
  // Ongoing profile move?
  if((ProfileExecuteState)state == PROFILE_EXECUTE_DONE) {
    if (profileInProgress_) setProfileInProgress(false);
    return;
  }

  // Yes ongoing profile move...
  ecmcMotorRecordAxis *pAxis;
  int segmentIndex=-1;
  int pvtBusy = -1;
  ecmcPVTSMType pvtCtrlSMState = ECMC_PVT_IDLE;

  // Check axes related information
  for (int axis = 0; axis < numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;
    // Check if axis is used for PVT
    int useAxis = 0;
    getIntegerParam(pAxis->drvlocal.axisId, profileUseAxis_, &useAxis);
    if (!useAxis) continue;
    if(pAxis->checkProfileStatus() != asynSuccess) {      
      abortProfile();
    }
    // Get segment number from first axis with valid number in use (only check busy for first axis..)
    if(segmentIndex < 0) {
      segmentIndex = pAxis->getProfileCurrentSegementID();
    }
    // get pvt busy from first axis with valid number in use (only check busy for first axis..)
    if(pvtBusy < 0) {
      if(pvtController_) {
        pvtBusy = pvtController_->getBusy();
        pvtCtrlSMState = pvtController_->getSMState();
      }
    }
  }

  // Segment index should also reflect point..
  setIntegerParam(profileCurrentPoint_, segmentIndex);
  
  // Set current trigger
  setIntegerParam(profileActualPulses_, ctrlLocal.pvtCurrentTriggerId + 1);

  // Other status..
  if((pvtCtrlSMState == ECMC_PVT_TRIGG_MOVE_AXES_TO_START || 
      pvtCtrlSMState == ECMC_PVT_WAIT_FOR_AXES_TO_REACH_START) && pvtBusy) {
    setIntegerParam(profileExecuteStatus_, PROFILE_STATUS_UNDEFINED);
    setIntegerParam(profileExecuteState_, PROFILE_EXECUTE_MOVE_START);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile moving to start...\n");
  } else if(pvtCtrlSMState == ECMC_PVT_EXECUTE_PVT && pvtBusy > 0) {
    setIntegerParam(profileExecuteStatus_, PROFILE_STATUS_UNDEFINED);
    setIntegerParam(profileExecuteState_, PROFILE_EXECUTE_EXECUTING);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile executing...\n");
  } else if(pvtBusy < 0 || (pvtController_->getErrorID() > 0)) {
    LOGERR("%s/%s:%d: ERROR: Profile status invalid: busy=%d, segment=%d, controllerError=0x%x.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           pvtBusy,
           segmentIndex,
           pvtController_->getErrorID());
    setIntegerParam(profileExecuteStatus_, PROFILE_STATUS_UNDEFINED);
    setIntegerParam(profileExecuteState_, PROFILE_EXECUTE_DONE);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile failure, aborting\n");
    abortProfile();
  } else if (pvtBusy == 0 && pvtCtrlSMState == ECMC_PVT_IDLE) {
    // Release every axis before publishing Done: a client may immediately
    // build the next profile from the completion callback.
    setProfileInProgress(false);
    setIntegerParam(profileExecuteStatus_, PROFILE_STATUS_SUCCESS);
    setIntegerParam(profileExecuteState_, PROFILE_EXECUTE_DONE);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile done\n");
  }
  setStringParam(profileExecuteMessage_, profileMessage_);
  //setIntegerParam(profileActualPulses_, 0);
  callParamCallbacks();
}

/* Handle all controller related writes here. All controller params are stored in address/axisNo 0
   All controller related info is stored in axis no 0 and getAxis retruns NULL (axis[0] = NULL).
   Not nice but probablbly mosty generic way todo it */
asynStatus ecmcMotorRecordController::writeFloat64(asynUser *pasynUser, epicsFloat64 value)
{
  int function = pasynUser->reason;
  ecmcMotorRecordAxis *pAxis = NULL;
  int axisNo = -1;
  asynStatus status = asynError;
  //static const char *functionName = "writeFloat64";

  pAxis = getAxis(pasynUser);

  // If axis is defined then all can be handled in asynMotorController (both axes and controller related)
  if (pAxis) {
    //printf("ecmcMotorRecordController::writeFloat64: pAxis is valid\n");
    status = asynMotorController::writeFloat64(pasynUser, value);
    if (status == asynSuccess && function == motorRecOffset_) {
      pAxis->setMotorRecordOffset(value);
    }
    return status;
  }

  // can be controller related (axisNo == 0)
  status = getAddress(pasynUser, &axisNo);
  if(status != asynSuccess || axisNo != ECMC_MR_CNTRL_ADDR) {
    LOGERR("%s/%s:%d: ERROR: Controller float64 write rejected: invalid address %d (status=%s).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           axisNo,
           ecmcMotorRecordstrStatus(status));
    return status;
  }

  // Must be controller related
  // write to lib

  if(function == profileFixedTime_) {
    // if time mode is changed also the pvt object needs to be rebuilt
    for (int axis = 0; axis < numAxes_; axis++) {      
      pAxis = getAxis(axis);
      if (!pAxis) continue;
        pAxis->invalidatePVTBuild();
    }
    profileBuilt_ = false;
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Fixed time changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  }  else if (function == profileAcceleration_) {
    profileBuilt_ = false;
    setIntegerParam(ECMC_MR_CNTRL_ADDR, profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Acceleration time changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  }
  status = setDoubleParam(ECMC_MR_CNTRL_ADDR,function, value);
  callParamCallbacks();
  return status;
}

/* Handle all controller related writes here. All controller params are stored in address/axisNo 0
   All controller related info is stored in axis no 0 and getAxis retruns NULL (axis[0] = NULL).
   Not nice but probablbly mosty generic way todo it */
asynStatus ecmcMotorRecordController::writeInt32(asynUser *pasynUser, epicsInt32 value) {

  int function = pasynUser->reason;
  asynStatus status = asynError;
  ecmcMotorRecordAxis *pAxis;
  int axisNo = -1;
  //static const char *functionName = "writeInt32";

  pAxis = getAxis(pasynUser);


  // If axis is defined then all can be handled in asynMotorController (both axes and controller related)
  if (pAxis) {
    status = asynMotorController::writeInt32(pasynUser, value);
    if (status == asynSuccess && function == motorRecDirection_) {
      pAxis->setMotorRecordDirection(value);
    }
    return status;
  }

  // can be controller related (axisNo == 0)
  status = getAddress(pasynUser, &axisNo);
  if(status != asynSuccess || axisNo!=ECMC_MR_CNTRL_ADDR) {
    LOGERR("%s/%s:%d: ERROR: Controller int32 write rejected: invalid address %d (status=%s).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           axisNo,
           ecmcMotorRecordstrStatus(status));
    return status;
  }

  // Must be controller related
  if (function == motorDeferMoves_) {
    status = asynMotorController::setDeferredMoves(value);     
  } else if (function == profileBuild_) {

    status = buildProfile();
  } else if (function == profileExecute_) {
    status = executeProfile();
  } else if (function == profileAbort_) {
    status = abortProfile();
  } else if (function == profileReadback_) {
    status = readbackProfile();
  } else if (function == profileNumPulses_) {
    // new pulse count require rebuild
    profileBuilt_ = false;
    setIntegerParam(ECMC_MR_CNTRL_ADDR,profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Pulse count changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  } else if (function == profileTimeMode_) {
    // if time mode is changed also the pvt object needs to be rebuilt
    for (int axis = 0; axis < numAxes_; axis++) {      
      pAxis = getAxis(axis);
      if (!pAxis) continue;
        pAxis->invalidatePVTBuild();
    }
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Time mode changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  } else if (function == profileNumPoints_) {
    profileBuilt_ = false;
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Num points changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  } else if (function == profileStartPulses_) {
    profileBuilt_ = false;
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Start pulses point changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  } else if (function == profileEndPulses_) {
    profileBuilt_ = false;
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "End pulses point changed, rebuild required...\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
  }

  if(status != asynSuccess) {
    return status;
  }

  // write to lib
  status = setIntegerParam(ECMC_MR_CNTRL_ADDR,function, value);
  callParamCallbacks();

  return status;
}

asynStatus ecmcMotorRecordController::abortProfile()
{
  LOGINFO("%s/%s:%d: INFO: abortProfile().\n",
          __FILE__,
          __FUNCTION__,
          __LINE__);

  // static const char *functionName = "abortProfile";
  int axis;
  asynMotorAxis *pAxis;
  
  for (axis=0; axis<numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;
    pAxis->abortProfile();
  }

  if(pvtController_) {
    if (ecmcRTMutex)epicsMutexLock(ecmcRTMutex);
    pvtController_->abortPVT();
    pvtController_->clearPVTAxes();
    if (ecmcRTMutex)epicsMutexUnlock(ecmcRTMutex);
  }

  setIntegerParam(profileExecuteState_, PROFILE_STATUS_UNDEFINED);
  setIntegerParam(profileReadbackStatus_, PROFILE_STATUS_UNDEFINED);
  setIntegerParam(profileCurrentPoint_, 0);
  setIntegerParam(profileActualPulses_, 0);
  setIntegerParam(profileExecuteStatus_,PROFILE_STATUS_ABORT);
  setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile aborted.\n");
  setStringParam(profileExecuteMessage_, profileMessage_);
  callParamCallbacks();
  return asynSuccess;
}

asynStatus ecmcMotorRecordController::buildProfile() {

  LOGINFO("%s/%s:%d: INFO: buildProfile().\n",
          __FILE__,
          __FUNCTION__,
          __LINE__);
  if(!profileInitialized_) {
    LOGERR("%s/%s:%d: ERROR: Profile build rejected: profile is not initialized.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile not initialized, command ignored..\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  if(!pvtController_) {
    LOGERR("%s/%s:%d: ERROR: Profile build rejected: PVT controller is NULL.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: pvtController_ == NULL, command ignored..\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  if(pvtController_->getBusy()) {
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile busy, command ignored..\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  // A failed rebuild must never leave a previously prepared profile executable.
  profileBuilt_ = false;
  if(profileValidateTime() !=asynSuccess) {
    setIntegerParam(profileBuildState_, PROFILE_BUILD_DONE);
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_FAILURE);
    callParamCallbacks();
    return asynError;
  }
  
  profileInProgress_ = false;
  profileMessage_[0] = '\0';
  setIntegerParam(profileBuildState_, PROFILE_BUILD_BUSY);
  setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
  setProfileMessage(profileMessage_, sizeof(profileMessage_), "Build in progress.\n");
  setStringParam(profileBuildMessage_, profileMessage_);
  callParamCallbacks();
  pvtController_->clearPVTAxes();

  int stat = 0;
  ecmcMotorRecordAxis *pAxis;
  for (int i=0; i < numAxes_; i++) {
    pAxis = getAxis(i);
    if (!pAxis) continue;
    stat = stat || pAxis->buildProfile() != asynSuccess;
  }

  if(stat) {
    LOGERR("%s/%s:%d: ERROR: Profile build failed: at least one axis build failed.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    setIntegerParam(profileBuildState_, PROFILE_BUILD_DONE);
    setIntegerParam(profileBuildStatus_, PROFILE_STATUS_FAILURE);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: axis::buildProfile() returned error.\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  profileBuilt_ = stat  ? false : true; 

  setIntegerParam(ECMC_MR_CNTRL_ADDR,profileBuildState_, PROFILE_BUILD_DONE);
  
  setIntegerParam(ECMC_MR_CNTRL_ADDR,profileBuildStatus_, PROFILE_STATUS_SUCCESS);
  setProfileMessage(profileMessage_, sizeof(profileMessage_), "Build profile succeeded\n");
  setStringParam(profileBuildMessage_, profileMessage_);
  callParamCallbacks();

  return asynSuccess;
}

// Override in order to be able to handle status from pAxis->initializeProfile()
asynStatus ecmcMotorRecordController::initializeProfile(size_t maxProfilePoints)
{  
  LOGINFO("%s/%s:%d: INFO: initializeProfile(maxPoints=%zu).\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          maxProfilePoints);
  profileInProgress_ = false;
  // An ecmcPvtSequence is needed to keep track of time and outputs and other things...
  
  if(asynPort == NULL) {
    LOGERR("%s/%s:%d: ERROR: Profile initialization failed: ECMC asyn port is NULL.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  ecmcPVTController * pvtCtrl = new ecmcPVTController(asynPort, getEcmcSampleTimeMS()/1000);
  if( !pvtCtrl ) {
    LOGERR("%s/%s:%d: ERROR: Profile initialization failed: could not create PVT controller.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  int errorCode = pvtCtrl->getErrorID();
  if (errorCode) {
    LOGERR("%s/%s:%d: ERROR: Profile initialization failed: PVT controller creation failed: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           getErrorString(errorCode),
           errorCode);
    delete pvtCtrl;
    return asynError;
  }

  // Assign PVT object.. (Not so nice to set this through global variable...
  pvtCtrl_ = pvtCtrl;  // global copy for ecmc RT
  pvtController_ = pvtCtrl_; // Access for every one else
  pvtController_->clearPVTAxes();
  int axis;
  ecmcMotorRecordAxis *pAxis;
  profileInitialized_ = 0;
  maxProfilePoints_ = maxProfilePoints;
  if (profileTimes_) free(profileTimes_);
  profileTimes_ = (double *)calloc(maxProfilePoints, sizeof(double));
  for (axis=0; axis<numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;
    if(pAxis->initializeProfile(maxProfilePoints) != asynSuccess) {
      LOGERR("%s/%s:%d: ERROR: Axis[%d]: Profile initialization failed.\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             pAxis->drvlocal.axisId);
      profileInitialized_ = 0;
      return asynError;
    }
  }

  profileInitialized_ = 1;
  return asynSuccess;
}

/** Called when asyn clients call pasynFloat64Array->write().
  * \param[in] pasynUser pasynUser structure that encodes the reason and address.
  * \param[in] value Pointer to the array to write.
  * \param[in] nElements Number of elements to write. */
asynStatus ecmcMotorRecordController::writeFloat64Array(asynUser *pasynUser, epicsFloat64 *value,
                                                  size_t nElements)
{
  int function = pasynUser->reason;
  asynMotorAxis *pAxis;
  static const char *functionName = "writeFloat64Array";
  int timeMode;
  
  if (nElements > maxProfilePoints_) nElements = maxProfilePoints_;
   
  if (function == profileTimeArray_) {
    memcpy(profileTimes_, value, nElements*sizeof(double));
    profileTimeArraySize_ = nElements;
    getIntegerParam(ECMC_MR_CNTRL_ADDR, profileTimeMode_, &timeMode);
    
    // invalidate if time array mode
    if(timeMode != PROFILE_TIME_MODE_FIXED) {
      profileBuilt_ = false;
      setIntegerParam(profileBuildStatus_, PROFILE_STATUS_UNDEFINED);
      setProfileMessage(profileMessage_, sizeof(profileMessage_), "Time array changed, rebuild required...\n");
      setStringParam(profileBuildMessage_, profileMessage_);
      callParamCallbacks();
    }
  } 
  else if (function == profilePositions_) {
    pAxis = getAxis(pasynUser);
    if (!pAxis) {
      LOGERR("%s/%s:%d: ERROR: Profile position write rejected: no axis for address.\n",
             __FILE__,
             __FUNCTION__,
             __LINE__);
      return asynError;
    }
    profileBuilt_ = false;
    return pAxis->defineProfile(value, nElements);
  } 
  else {
    asynPrint(pasynUserSelf, ASYN_TRACE_ERROR,
      "%s:%s: unknown parameter number %d\n", 
      driverName, functionName, function);
    return asynError ;
  }
  return asynSuccess;
}

asynStatus ecmcMotorRecordController::executeProfile() {
  if(!profileInitialized_) {
    LOGERR("%s/%s:%d: ERROR: Profile execute rejected: profile is not initialized.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  if(!profileBuilt_) {
    LOGERR("%s/%s:%d: ERROR: Profile execute rejected: profile is not built.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  asynStatus status = asynSuccess;
  LOGINFO("%s/%s:%d: INFO: executeProfile().\n",
          __FILE__,
          __FUNCTION__,
          __LINE__);
  int axis;
  ecmcMotorRecordAxis *pAxis;
  setIntegerParam(profileReadbackStatus_, PROFILE_STATUS_UNDEFINED);


  if(!pvtController_) { 
    LOGERR("%s/%s:%d: ERROR: Profile execute rejected: PVT controller is NULL.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }
  if(pvtController_->getBusy()) {
    LOGERR("%s/%s:%d: ERROR: Profile execute rejected: profile move is busy.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return asynError;
  }

  pvtController_->abortPVT();
  /* 
    Collect trigger info (and write to pvtController after ecmcMotorRecord->executeProfile, below)
    profileStartPulses_
    profileEndPulses_
    profileNumPulses_
    profileActualPulses_
  */

  int startPulse, endPulse, numPulses;
  status = getIntegerParam(profileStartPulses_, &startPulse);
  if(status != asynSuccess) {
     LOGERR(
      "%s/%s:%d: ERROR: Failed read profileStartPulses_.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__);
    return asynError;
  }

  status = getIntegerParam(profileEndPulses_, &endPulse);
  if(status != asynSuccess) {
     LOGERR(
      "%s/%s:%d: ERROR: Failed read profileEndPulses_.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__);
    return asynError;
  }

  status = getIntegerParam(profileNumPulses_, &numPulses);
  if(status != asynSuccess) {
     LOGERR(
      "%s/%s:%d: ERROR: Failed read profileNumPulses_.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__);
    return asynError;
  }

  if((size_t)numPulses > maxProfilePoints_) {
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "PVT: Output pulse count cannot be higher than %zu\n",maxProfilePoints_);
    setStringParam(profileExecuteMessage_, profileMessage_);
    abortProfile();
    return asynError;
  }

  // Clean pvt object
  pvtController_->clearPVTAxes();

  for (axis=0; axis<numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;

    if((status = pAxis->executeProfile()) != asynSuccess) {
      // Something went wrong. Stop all axes..      
      setProfileMessage(profileMessage_, sizeof(profileMessage_), "Axis %d reported an error during profile execute; aborting profile move.\n",pAxis->drvlocal.axisId);
      setStringParam(profileExecuteMessage_, profileMessage_);
      abortProfile();
      return status;
    }
  }
  // Trigg new sequence all axes (ensure in same scan)
  if (ecmcRTMutex)epicsMutexLock(ecmcRTMutex);
  pvtController_->setExecute(0);
  pvtController_->setExecute(1);
  if (ecmcRTMutex)epicsMutexUnlock(ecmcRTMutex);
  profileInProgress_ = true;
  setIntegerParam(profileExecuteState_, PROFILE_EXECUTE_MOVE_START);
  setIntegerParam(profileExecuteStatus_, PROFILE_STATUS_UNDEFINED);
  setIntegerParam(profileCurrentPoint_, 0);
  setIntegerParam(profileActualPulses_, 0);

  setProfileMessage(profileMessage_, sizeof(profileMessage_), "Profile started\n");
  setStringParam(profileExecuteMessage_, profileMessage_);

  callParamCallbacks();

  return status;
}

asynStatus ecmcMotorRecordController::readbackProfile() {

  int axis;
  bool statOK = true;
  ecmcMotorRecordAxis *pAxis;
  
  for (axis=0; axis<numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;
    // Check if axis is used for PVT
    int useAxis = 0;
    getIntegerParam(pAxis->drvlocal.axisId, profileUseAxis_, &useAxis);
    if (!useAxis) continue;
    statOK &= pAxis->readbackProfile() == asynSuccess;
  }
    
  setIntegerParam(profileReadbackState_, PROFILE_READBACK_DONE);
  
  if(statOK) {
    setIntegerParam(profileReadbackStatus_, PROFILE_STATUS_SUCCESS);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Readback done\n");
    setStringParam(profileReadbackMessage_, profileMessage_);
  } else {
    setIntegerParam(profileReadbackStatus_, PROFILE_STATUS_FAILURE);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Readback failed\n");
    setStringParam(profileReadbackMessage_, profileMessage_);
  }
  callParamCallbacks();

  return statOK ? asynSuccess : asynError;
}

void ecmcMotorRecordController::setProfileInProgress(bool progress) {
  profileInProgress_ = progress;
  ecmcMotorRecordAxis *pAxis = NULL;
  // Check axes related information
  for (int axis = 0; axis < numAxes_; axis++) {
    pAxis = getAxis(axis);
    if (!pAxis) continue;
    pAxis->profileInProgress_ = progress;
  }
}

asynStatus ecmcMotorRecordController::profileValidateTime() {
  double time;
  int timeMode;
  ecmcMotorRecordAxis *pAxis = NULL;
  double pulseStartTime = -1;
  double pulseEndTime = -1;
  double pulseTimeBetween = -1;
  double accTime = -1;
  int pulseCount = -1;
  int pointsCount = -1;
  int pulseStartId = -1;
  int pulseEndId = -1;
  double accumulatedTime =-1;

  getIntegerParam(ECMC_MR_CNTRL_ADDR, profileNumPulses_, &pulseCount);
  getIntegerParam(ECMC_MR_CNTRL_ADDR, profileNumPoints_, &pointsCount);
  getIntegerParam(ECMC_MR_CNTRL_ADDR, profileStartPulses_, &pulseStartId);
  getIntegerParam(ECMC_MR_CNTRL_ADDR, profileEndPulses_, &pulseEndId);
  getIntegerParam(ECMC_MR_CNTRL_ADDR, profileTimeMode_, &timeMode);
  getDoubleParam(ECMC_MR_CNTRL_ADDR,  profileFixedTime_, &time);
  getDoubleParam(ECMC_MR_CNTRL_ADDR,  profileAcceleration_, &accTime);

  if(pointsCount < 2 || static_cast<size_t>(pointsCount) > maxProfilePoints_) {
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Invalid profile point count.\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  if(timeMode != PROFILE_TIME_MODE_FIXED &&
     static_cast<size_t>(pointsCount) > profileTimeArraySize_) {
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Point count exceeds time array size.\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  if(pulseCount > 0 && pulseStartId > pointsCount) {
    LOGERR("%s/%s:%d: ERROR: Profile build rejected: start pulse id %d is higher than point count %d.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           pulseStartId,
           pointsCount);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Start pulse id higher than point count.\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;
  }

  if(pulseCount > 0 && pulseEndId > pointsCount) {
    LOGWARNING("%s/%s:%d: WARNING: Profile end pulse id %d is higher than point count %d; using last point as pulse end id.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           pulseEndId,
           pointsCount);
  }

  if(timeMode == PROFILE_TIME_MODE_FIXED) {
    if(time <= 0) {
      LOGERR("%s/%s:%d: ERROR: Profile build rejected: fixed time %lf must be > 0.0 seconds.\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             time);
      setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Time invalid, must be > 0 seconds.\n");
      setStringParam(profileBuildMessage_, profileMessage_);
      callParamCallbacks();
      return asynError;
    }
    // Start and end time for pulses for const time per point
    pulseStartTime = accTime + time *(pulseStartId-1);
    pulseEndTime = accTime + time *(pulseEndId-1);
  } else {

    //Array
    // Check that times are valid
    accumulatedTime = accTime;
    for(int i = 0; i < (int)profileTimeArraySize_ ; i++) {
      // latch start time
      if(i == (pulseStartId-1)) {        
        pulseStartTime = accumulatedTime;
      }
      if(i == (pulseEndId-1)) {
        pulseEndTime = accumulatedTime;
      }
      accumulatedTime+=profileTimes_[i];
      if(profileTimes_[i] <= 0) {
        LOGERR("%s/%s:%d: ERROR: Profile build rejected: time[%d]=%lf must be > 0.0 seconds.\n",
               __FILE__,
               __FUNCTION__,
               __LINE__,
               i,
               profileTimes_[i]);
        setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Invalid time in time array. Time values must be >= 0.0 seconds.\n");
        setStringParam(profileBuildMessage_, profileMessage_);
        callParamCallbacks();
        return asynError;
      }
    }
     // Ensure that profile position array is of same size as time array
    for (int i=0; i < numAxes_; i++) {
      pAxis = getAxis(i);
      if (!pAxis) continue;
      if(pAxis->getPVTEnabled() && (pAxis->getProfilePointCount() != profileTimeArraySize_)) {
        LOGERR("%s/%s:%d: ERROR: Axis[%d]: Profile build rejected: time array size (%zu) does not match position array size (%zu).\n",
               __FILE__,
               __FUNCTION__,
               __LINE__,
               pAxis->drvlocal.axisId,
               profileTimeArraySize_,
               pAxis->getProfilePointCount());
        setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Time array size does not match position array size.\n");
        setStringParam(profileBuildMessage_, profileMessage_);
        callParamCallbacks();
        return asynError;    
      }
    }
  }

  // Triggering time between
  if(pulseCount <= 1) {
    pulseTimeBetween = 0;  // Only one trigger
    pulseEndTime = pulseStartTime;
  } else {
    pulseTimeBetween = (pulseEndTime-pulseStartTime) / (pulseCount-1);
  }

  LOGINFO("%s/%s:%d: INFO: profileValidateTime(): triggers start=%lf, interval=%lf, end=%lf, pulseCount=%d.\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          pulseStartTime,
          pulseTimeBetween,
          pulseEndTime,
          pulseCount);
 
  if( (pulseCount > 0) && ((pulseStartTime < 0) || (pulseStartTime > pulseEndTime))){
    LOGERR("%s/%s:%d: ERROR: Profile build rejected: pulse timing mismatch (start=%lf, end=%lf).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           pulseStartTime,
           pulseEndTime);
    setProfileMessage(profileMessage_, sizeof(profileMessage_), "Error: Pulse time mismatch.\n");
    setStringParam(profileBuildMessage_, profileMessage_);
    callParamCallbacks();
    return asynError;    
  }
  
  if (ecmcRTMutex)epicsMutexLock(ecmcRTMutex);
  if(pulseCount > 0){
    pvtController_->setTriggerInfo(pulseStartTime, pulseTimeBetween,
                                     pulseEndTime, pulseCount);
  } else {
    // disable triggering
    pvtController_->setTriggerInfo(-1,-1,-1, 0);
  }
  if (ecmcRTMutex)epicsMutexUnlock(ecmcRTMutex);

  return asynSuccess;
}

/** Returns a pointer to an ecmcMotorRecordAxis object.
  * Returns NULL if the axis number encoded in pasynUser is invalid.
  * \param[in] pasynUser asynUser structure that encodes the axis index number. */
ecmcMotorRecordAxis* ecmcMotorRecordController::getAxis(asynUser *pasynUser)
{
    int axisNo;
    
    getAddress(pasynUser, &axisNo);
    return getAxis(axisNo);
}

/** Returns a pointer to an ecmcMotorRecordAxis object.
  * Returns NULL if the axis number is invalid.
  * \param[in] axisNo Axis index number. */
ecmcMotorRecordAxis* ecmcMotorRecordController::getAxis(int axisNo)
{
    if ((axisNo < 0) || (axisNo >= numAxes_)) return NULL;
    return pAxes_[axisNo];
}

// Get the ecmc PVT controller object
ecmcPVTController * ecmcMotorRecordController::getPVTController() {
  return pvtController_;
}

// Enable PVT functionalities for a certain axis
asynStatus ecmcMotorRecordController::enableAxisPVTFunc(int axisNo, int enable) {
  if(!getAxis(axisNo)) {
    LOGERR("%s/%s:%d: ERROR: Axis[%d]: Failed to %s PVT functionality: axis not found.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           axisNo,
           enable ? "enable" : "disable");
    return asynError;
  }
  getAxis(axisNo)->setEnablePVTFunc(enable);
  return asynSuccess;
}

/** Reports on status of the driver
  * \param[in] fp The file pointer on which report information will be written
  * \param[in] level The level of report detail desired
  *
  * If details > 0 then information is printed about each axis.
  * After printing controller-specific information it calls asynMotorController::report()
  */
void ecmcMotorRecordController::report(FILE *fp, int level) {
  fprintf(fp,
          "ECMC motor record driver %s, numAxes=%d, moving poll period=%f, idle poll period=%f\n",
          this->portName,
          numAxes_,
          ctrlLocal.movingPollPeriod,
          ctrlLocal.idlePollPeriod);

  if (level > 0) {
    ecmcMotorRecordAxis *tempAxis = NULL;

    for (int i = 0; i < numAxes_; i++) {
      tempAxis = getAxis(i);

      if (tempAxis) {
        tempAxis->report(fp, level);
      }
    }
  }

  // Call the base class method
  asynMotorController::report(fp,
                              level);
}

/** Code for iocsh registration */
static const iocshArg ecmcMotorRecordCreateControllerArg0 =
{ "Port name", iocshArgString };
static const iocshArg ecmcMotorRecordCreateControllerArg1 =
{ "NOT_USED", iocshArgString };
static const iocshArg ecmcMotorRecordCreateControllerArg2 =
{ "NOT_USED", iocshArgInt };
static const iocshArg ecmcMotorRecordCreateControllerArg3 =
{ "Moving poll period (ms)", iocshArgInt };
static const iocshArg ecmcMotorRecordCreateControllerArg4 =
{ "Idle poll period (ms)", iocshArgInt };
static const iocshArg ecmcMotorRecordCreateControllerArg5 =
{ "options", iocshArgString };
static const iocshArg *const ecmcMotorRecordCreateControllerArgs[] = {
  &ecmcMotorRecordCreateControllerArg0,
  &ecmcMotorRecordCreateControllerArg1,
  &ecmcMotorRecordCreateControllerArg2,
  &ecmcMotorRecordCreateControllerArg3,
  &ecmcMotorRecordCreateControllerArg4,
  &ecmcMotorRecordCreateControllerArg5 };
static const iocshFuncDef    ecmcMotorRecordCreateControllerDef =
{ strEcmcCreateControllerDef, 6,
  ecmcMotorRecordCreateControllerArgs };
static void ecmcMotorRecordCreateContollerCallFunc(const iocshArgBuf *args) {
  ecmcMotorRecordCreateController(args[0].sval, args[1].sval, args[2].ival,
                                  args[3].ival, args[4].ival, args[5].sval);
}

/* ecmcMotorRecordCreateAxis */
static const iocshArg ecmcMotorRecordCreateAxisArg0 =
{ "Controller port name", iocshArgString };
static const iocshArg ecmcMotorRecordCreateAxisArg1 =
{ "Axis number", iocshArgInt };
static const iocshArg ecmcMotorRecordCreateAxisArg2 =
{ "axisFlags", iocshArgInt };
static const iocshArg ecmcMotorRecordCreateAxisArg3 =
{ "axisOptionsStr", iocshArgString };
static const iocshArg * const ecmcMotorRecordCreateAxisArgs[] =
{ &ecmcMotorRecordCreateAxisArg0,
  &
  ecmcMotorRecordCreateAxisArg1,
  &
  ecmcMotorRecordCreateAxisArg2,
  &
  ecmcMotorRecordCreateAxisArg3 };
static const iocshFuncDef ecmcMotorRecordCreateAxisDef =
{ strEcmcCreateAxisDef, 4,
  ecmcMotorRecordCreateAxisArgs };

static void ecmcMotorRecordCreateAxisCallFunc(const iocshArgBuf *args) {
  ecmcMotorRecordCreateAxis(args[0].sval,
                            args[1].ival,
                            args[2].ival,
                            args[3].sval);
}

asynStatus ecmcCreateProfile(const char *asynPort,       /* specify which controller by port name */
                            int maxPoints)               /* maximum number of profile points */
{
  ecmcMotorRecordController *pC;
  static const char *functionName = "ecmcCreateProfile";

  pC = (ecmcMotorRecordController*) findAsynPortDriver(asynPort);
  if (!pC) {
    LOGERR("%s/%s:%d: ERROR: %s: port %s not found.\n",
           __FILE__,
           functionName,
           __LINE__,
           driverName,
           asynPort);
    return asynError;
  }
  pC->lock();
  pC->initializeProfile(maxPoints);
  pC->unlock();
  return asynSuccess;
}

/* ecmcCreateProfile */
static const iocshArg ecmcCreateProfileArg0 = {"Controller port name", iocshArgString};
static const iocshArg ecmcCreateProfileArg1 = {"Max points", iocshArgInt};
static const iocshArg * const ecmcCreateProfileArgs[] = {&ecmcCreateProfileArg0,
                                                         &ecmcCreateProfileArg1};
static const iocshFuncDef ecmcCreateProfileCallFuncDef = {"ecmcCreateProfile", 2, ecmcCreateProfileArgs};

static void ecmcCreateProfileCallFunc(const iocshArgBuf *args)
{
  ecmcCreateProfile(args[0].sval, args[1].ival);
}

asynStatus ecmcEnablePVTForAxis(const char *asynPort,         /* specify which controller by port name */
                                int axisId,
                                int enable)
{
  ecmcMotorRecordController *pC;
  static const char *functionName = "ecmcEnablePVTForAxis";

  pC = (ecmcMotorRecordController*) findAsynPortDriver(asynPort);
  if (!pC) {
    LOGERR("%s/%s:%d: ERROR: %s: port %s not found.\n",
           __FILE__,
           functionName,
           __LINE__,
           driverName,
           asynPort);
    return asynError;
  }
  pC->lock();
  pC->enableAxisPVTFunc(axisId, enable);
  pC->unlock();
  return asynSuccess;
}

/* ecmcEnablePVTForAxis */
static const iocshArg ecmcEnablePVTForAxisArg0 = {"Controller port name", iocshArgString};
static const iocshArg ecmcEnablePVTForAxisArg1 = {"Axis index", iocshArgInt};
static const iocshArg ecmcEnablePVTForAxisArg2 = {"Enable PVT", iocshArgInt};
static const iocshArg * const ecmcEnablePVTForAxisArgs[] = {&ecmcEnablePVTForAxisArg0,
                                                            &ecmcEnablePVTForAxisArg1,
                                                            &ecmcEnablePVTForAxisArg2};
static const iocshFuncDef ecmcEnablePVTForAxisCallFuncDef = {"ecmcEnablePVTForAxis", 3, ecmcEnablePVTForAxisArgs};

static void ecmcEnablePVTForAxisCallFunc(const iocshArgBuf *args)
{
  ecmcEnablePVTForAxis(args[0].sval, args[1].ival, args[2].ival);
}

// register all the iocsh funcs
static void ecmcMotorRecordControllerRegister(void) {
  iocshRegister(&ecmcMotorRecordCreateControllerDef,
                ecmcMotorRecordCreateContollerCallFunc);
  iocshRegister(&ecmcMotorRecordCreateAxisDef,
                ecmcMotorRecordCreateAxisCallFunc);
  iocshRegister(&ecmcCreateProfileCallFuncDef,
                ecmcCreateProfileCallFunc);
  iocshRegister(&ecmcEnablePVTForAxisCallFuncDef,
                ecmcEnablePVTForAxisCallFunc);
}

extern "C" {
epicsExportRegistrar(ecmcMotorRecordControllerRegister);
}
