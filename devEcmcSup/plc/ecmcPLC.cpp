/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcPLC.cpp
*
*  Created on: Oct 5, 2018
*      Author: anderssandstrom
*
\*************************************************************************/

#include <stdexcept>
#include "ecmcPLC.h"
#include "ecmcOctetIF.h"        // Log Macros
#include "ecmcErrorsList.h"
#include "ecmcRtLogger.h"
#include "ecmcDefinitions.h"
#include "ecmcMotion.h"
#include "ecmcAxisBase.h"
#include "ecmcEc.h"
#include "ecmcDataStorage.h"
#include "ecmcAsynPortDriver.h"
#include "ecmcPluginLib.h"
#include "ecmcPLCMain.h"
#include "ecmcPLCTask.h"
#include "ecmcPLCLib.h"
#include "ecmcLookupTable.h"

#define ecmcRtLoggerLogDebugSourceIndex(plcIndex, ...) \
  ECMC_RT_LOG_PLC_DEBUG(plcIndex, __VA_ARGS__)

extern ecmcAxisBase *axes[ECMC_MAX_AXES];
extern ecmcAxisGroup *axisGroups[ECMC_MAX_AXES];
extern ecmcEc *ec;
extern ecmcDataStorage *dataStorages[ECMC_MAX_DATA_STORAGE_OBJECTS];
extern ecmcPLCMain     *plcs;
extern ecmcAsynPortDriver *asynPort;
extern double mcuFrequency;
extern int    sampleRateChangeAllowed;
extern ecmcPluginLib *plugins[ECMC_MAX_PLUGINS];
extern ecmcShm shmObj;
extern ecmcLookupTable<double, double>  *luts[ECMC_MAX_LUTS];

int createPLC(int index,  double cycleTimeMs, int axisPLC) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC create request: index=%d, cycleTimeMs=%lf, axisPLC=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  cycleTimeMs,
                                  axisPLC);

  // Set sample rate to realtime thread sample rate if -1
  if (cycleTimeMs == -1) {
    cycleTimeMs = 1 / mcuFrequency * 1000;
  }

  if (cycleTimeMs / 1000 < (1 / mcuFrequency)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: PLC cycletime out of range."
      " Cycle time must be higher than realtime thread (time >= %lf ms)."
      " (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      (1 / mcuFrequency * 1000),
      ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE);
    return ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE;
  }

  // Sample rate fixed
  sampleRateChangeAllowed = 0;

  if (!plcs) {
    plcs = new ecmcPLCMain(ec, mcuFrequency, asynPort);
  }

  if (axisPLC) {
    if ((index < 0) || (index >= ECMC_MAX_PLCS + ECMC_MAX_AXES)) {
      return ERROR_MAIN_PLC_INDEX_OUT_OF_RANGE;
    }
  } else {
    if ((index < 0) || (index >= ECMC_MAX_PLCS)) {
      return ERROR_MAIN_PLC_INDEX_OUT_OF_RANGE;
    }
  }

  if (!ec) return ERROR_MAIN_EC_NOT_INITIALIZED;

  // Set axis grp pointers (for the already configuered axes)
  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    plcs->setAxisGroupArrayPointer(axisGroups[i], i);
  }

  // Set axes pointers (for the already configuered axes)
  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    plcs->setAxisArrayPointer(axes[i], i);
  }

  // Set data storage pointers
  for (int i = 0; i < ECMC_MAX_DATA_STORAGE_OBJECTS; i++) {
    plcs->setDataStoragePointer(dataStorages[i], i);
  }

  // Set plugin pointers
  for (int i = 0; i < ECMC_MAX_PLUGINS; i++) {
    plcs->setPluginPointer(plugins[i], i);
  }

  int skipCycles = cycleTimeMs * mcuFrequency / 1000 - 1;

  if (skipCycles < 0) {
    return ERROR_MAIN_PLCS_SKIPCYCLES_INVALID;
  }

  return plcs->createPLC(index, skipCycles);
}

int deletePLC(int index) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC delete request: index=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->deletePLC(index);
}

int setPLCExpr(int index, char *expr) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC set expression request: index=%d, value=%s.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  expr);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->setExpr(index, expr);
}

int appendPLCExpr(int index, char *expr) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC append expression request: index=%d, value=%s.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  expr);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->appendExprLine(index, expr);
}

int loadPLCFile(int index, char *fileName) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC load file request: index=%d, file=%s.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  fileName);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->loadPLCFile(index, fileName);
}

int loadPLCLibFile(int   index,
                   char *fileName) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC load library request: index=%d, file=%s.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  fileName);
  CHECK_PLCS_RETURN_IF_ERROR();

  try {
    ecmcPLCLib *lib = new ecmcPLCLib(fileName);
    int errorCode = plcs->addLib(index, lib);
    if (errorCode) {
      delete lib;
    }
    return errorCode;
  }
  catch (const std::exception& e) {
    ecmcRtLoggerLogError("%s/%s:%d: Invalid PLC-lib file %s: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           fileName,
           e.what(),
           ERROR_PLCS_LIB_FILE_INVALID);
    return ERROR_PLCS_LIB_FILE_INVALID;
  }
}

int clearPLCExpr(int index) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC clear expression request: index=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->clearExpr(index);
}

int compilePLCExpr(int index) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC compile expression request: index=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->compileExpr(index);
}

extern app_mode_type appModeCmd, appModeStat;

int setOnlinePlcWrites(int enable) {
  if (appModeCmd != ECMC_MODE_CONFIG || appModeStat != ECMC_MODE_CONFIG)
    return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;
  if (enable != 0 && enable != 1) return ERROR_PLCS_INVALID_VAR_NAME;
  CHECK_PLCS_RETURN_IF_ERROR();
  plcs->onlinePlcWrites = enable != 0;
  return 0;
}

int submitOnlinePlcWrite(int index, const char* name, double value, int token) {
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->submitOnlinePlcWrite(index, name, value, token);
}

int getOnlinePlcWriteStatus(int token, int* status) {
  CHECK_PLCS_RETURN_IF_ERROR();
  *status = plcs->plcWriteMailbox.status(token);
  return 0;
}

int getOnlinePlcWriteToken(int* token) {
  CHECK_PLCS_RETURN_IF_ERROR();
  *token = plcs->plcWriteMailbox.lastToken();
  return 0;
}

int writePLCVar(int index, const char *varName, double value) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC write variable request: index=%d, varName=%s, value=%lf.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  varName,
                                  value);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->writeStaticPLCVar(index, varName, value);
}

int readPLCVar(int index, const char *varName, double *value) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC read variable request: index=%d, varName=%s.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  varName);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->readStaticPLCVar(index, varName, value);
}

int setPLCEnable(int index, int enable) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC enable request: index=%d, enable=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  enable);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->setEnable(index, enable);
}

int setPLCStartAfterEpics(int index, int enable) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC start-after-EPICS request: index=%d, enable=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index,
                                  enable);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->setStartAfterEpics(index, enable);
}

int getPLCEnable(int index, int *enabled) {
  ecmcRtLoggerLogDebugSourceIndex(index,
                                  "%s/%s:%d: DEBUG: PLC get enable request: index=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  index);
  CHECK_PLCS_RETURN_IF_ERROR();
  return plcs->getEnable(index, enabled);
}

const char* getPLCExpr(int plcIndex, int *error) {
  ecmcRtLoggerLogDebugSourceIndex(plcIndex,
                                  "%s/%s:%d: DEBUG: PLC get expression request: plcIndex=%d.\n",
                                  __FILE__,
                                  __FUNCTION__,
                                  __LINE__,
                                  plcIndex);

  if ((plcIndex >= ECMC_MAX_PLCS + ECMC_MAX_AXES) || (plcIndex < 0)) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC index out of range.\n",
                         __FILE__,
                         __FUNCTION__,
                         __LINE__);
    *error = ERROR_PLCS_INDEX_OUT_OF_RANGE;
    return "";
  }

  if (!plcs) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC object is NULL.\n",
                         __FILE__,
                         __FUNCTION__,
                         __LINE__);
    *error = ERROR_MAIN_PLCS_NULL;
    return "";
  }

  int errorLocal    = 0;
  std::string *expr = plcs->getExpr(plcIndex, &errorLocal);

  if (errorLocal) {
    *error = errorLocal;
    return "";
  }

  return expr->c_str();
}
