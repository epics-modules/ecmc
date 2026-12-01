/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcPLCTask.cpp
*
*  Created on: Oct 4, 2018
*      Author: anderssandstrom
*
\*************************************************************************/

#include "ecmcPLCTask.h"
#include "ecmcPlcDiagnostic.h"
#include "ecmcPlcProfile.h"
#include "ecmcErrorsList.h"
#include "ecmcRtLogger.h"
#include "ecmcPLCTask_libDs.inc"
#include "ecmcPLCTask_libEc.inc"
#include "ecmcPLCTask_libMc.inc"
#include "ecmcPLCTask_libFileIO.inc"
#include "ecmcPLCTask_libMisc.inc"
#include <new>

#define ecmcPLCTaskAddFunction(cmd, func) {\
          errorCode = exprtk_->addFunction(cmd, func);\
          cmdCounter++;\
          if (errorCode) {\
            return errorCode;\
          }\
}\

ecmcPLCTask::ecmcPLCTask(int                 plcIndex,
                         int                 skipCycles,
                         double              mcuFreq,
                         ecmcAsynPortDriver *asynPortDriver) {
  initVars();
  plcIndex_          = plcIndex;
  skipCycles_        = skipCycles;
  asynPortDriver_    = asynPortDriver;
  functionLibs_.clear();
  try {
    exprtk_ = new exprtkWrap();
  } catch (std::bad_alloc& ex) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC[%d]: exprtk allocation failed.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           plcIndex);
    setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_MAIN_EXCEPTION);
    return;
  }
  mcuFreq_           = mcuFreq;
  plcScanTimeInSecs_ = 1 / mcuFreq_ * (skipCycles + 1);
  int errorCode      = initAsyn(plcIndex);
  if (errorCode) {
    setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }
}

ecmcPLCTask::~ecmcPLCTask() {
  ecmcPlcDiagnostic::invalidate(plcIndex_);
  for (int i = 0; i < ECMC_MAX_PLC_VARIABLES; i++) {
    delete localArray_[i];
    localArray_[i] = NULL;
  }
}

void ecmcPLCTask::initVars() {
  errorReset();
  plcIndex_            = 0;
  exprStr_             = "";
  exprStrRaw_          = "";
  compiled_            = false;
  globalVariableCount_ = 0;
  localVariableCount_  = 0;
  readVariableCount_ = 0;
  globalWriteVariableCount_ = 0;
  inStartup_           = 1;
  skipCycles_          = 0;
  skipCyclesCounter_   = 0;
  plcScanTimeInSecs_   = 0;

  for (int i = 0; i < ECMC_MAX_PLC_VARIABLES; i++) {
    globalArray_[i] = NULL;
    localArray_[i]  = NULL;
  }

  for (int i = 0; i < ECMC_MAX_PLUGINS; i++) {
    plugins_[i]          = 0;
    libPluginsLoaded_[i] = 0;
  }
  firstScanDone_   = 0;
  libMcLoaded_     = 0;
  libEcLoaded_     = 0;
  libDsLoaded_     = 0;
  libFileIOLoaded_ = 0;
  libMiscLoaded_   = 0;
  asynPortDriver_  = 0;
  newExpr_         = 0;
  mcuFreq_         = MCU_FREQUENCY;
  asynParamExpr_   = NULL;
}

int ecmcPLCTask::addAndRegisterLocalVar(char *localVarStr) {
  // Already added?
  if (localVarExist(localVarStr)) {
    return 0;
  }

  if ((localVariableCount_ >= ECMC_MAX_PLC_VARIABLES - 1) ||
      (localVariableCount_ < 0)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: PLC local variable count excedded. Adding %s failed (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      localVarStr,
      ERROR_PLC_VARIABLE_COUNT_EXCEEDED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_VARIABLE_COUNT_EXCEEDED);
  }

  localArray_[localVariableCount_] = new ecmcPLCDataIF(plcIndex_,
                                                       plcScanTimeInSecs_ * 1000,
                                                       localVarStr,
                                                       ECMC_RECORDER_SOURCE_STATIC_VAR,
                                                       asynPortDriver_);
  int errorCode = localArray_[localVariableCount_]->getErrorID();

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: PLC local variable: Create data interface failed. Adding %s failed (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      localVarStr,
      errorCode);
    delete localArray_[localVariableCount_];
    localArray_[localVariableCount_] = NULL;
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }

  if (exprtk_->addVariable(localVarStr,
                           localArray_[localVariableCount_]->getDataRef())) {
    ecmcRtLoggerLogError("%s/%s:%d: Failed to add variable %s to exprtk  (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           localVarStr,
           ERROR_PLC_ADD_VARIABLE_FAIL);
    delete localArray_[localVariableCount_];
    localArray_[localVariableCount_] = NULL;
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_ADD_VARIABLE_FAIL);
  }

  localVariableCount_++;
  rebuildVariableAccessLists();
  return 0;
}

int ecmcPLCTask::compile() {
  ecmcPlcDiagnostic::invalidate(plcIndex_);
  exprtk_->setExpression(exprStr_);
  std::vector<std::string> varList;

  if (exprtk_->compile()) {
    compiled_ = false;
    const std::string parserError = exprtk_->getParserError();
    LOGERR("%s/%s:%d: ERROR: PLC%d compile error: %s.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           plcIndex_,
           parserError.c_str());
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC%d compile error. Full diagnostics printed to shell.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           plcIndex_);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_PLC_COMPILE_ERROR);
  }

  rebuildVariableAccessLists();
  compiled_   = true;
  newExpr_    = false;
  // Compile/configuration context only; do not touch this store in execute().
  // Length framing preserves the complete processed source, including newlines.
  try {
    std::string metadata=std::to_string(exprStr_.size())+"\n";
    if (exprStr_.size()+64<=ecmcPlcDiagnostic::capacity) {
      metadata+=exprStr_;
      metadata+="\n";
      for (int i=0;i<localVariableCount_;++i)
        if (localArray_[i]) metadata+=std::string("L\t")+localArray_[i]->getVarName()+"\n";
      for (int i=0;i<globalVariableCount_;++i)
        if (globalArray_[i]) metadata+=std::string("G\t")+globalArray_[i]->getVarName()+"\n";
      ecmcPlcDiagnostic::publish(plcIndex_,std::move(metadata),localVariableCount_+globalVariableCount_);
    }
  } catch (...) {
    // Diagnostics must not prevent a successful PLC compilation.
  }
  exprStrRaw_ = "";
  return 0;
}

bool ecmcPLCTask::getCompiled() {
  return compiled_;
}

void ecmcPLCTask::rebuildVariableAccessLists() {
  readVariableCount_ = 0;
  globalWriteVariableCount_ = 0;
  // Preserve local-before-global read order. Only immutable source type is
  // used for membership; read-only status is checked live during execution.
  for (int i = 0; i < localVariableCount_; ++i) {
    if (localArray_[i] && localArray_[i]->needsRead()) {
      readArray_[readVariableCount_++] = localArray_[i];
    }
  }
  for (int i = 0; i < globalVariableCount_; ++i) {
    auto *const variable = globalArray_[i];
    if (variable && variable->needsRead()) {
      readArray_[readVariableCount_++] = variable;
      globalWriteArray_[globalWriteVariableCount_++] = variable;
    }
  }
}

int ecmcPLCTask::execute(bool ecOK) {
  if (!compiled_ || (skipCyclesCounter_ < skipCycles_)) {
    skipCyclesCounter_++;
    return 0;
  }
  skipCyclesCounter_ = 0;

  if (ecOK) {
    inStartup_ = 0;
  }

  // Wait for EC OK
  if (!ecOK && inStartup_) {
    return 0;
  }

  if (!exprtk_) {
    return 0;
  }

  const unsigned profileCommand = ecmcPlcProfile::command(plcIndex_);
  const bool profileActive = (profileCommand & 1u) != 0;
  ecmcPlcProfile::Clock::time_point profileTimes[5];
  if (profileActive) profileTimes[0] = ecmcPlcProfile::Clock::now();
  const int readCount = readVariableCount_;
  for (int i = 0; i < readCount; i++) {
    readArray_[i]->read();
  }

  if (profileActive) profileTimes[1] = ecmcPlcProfile::Clock::now();
  // Run equation
  exprtk_->refresh();
  if (profileActive) profileTimes[2] = ecmcPlcProfile::Clock::now();

  const int localCount = localVariableCount_;
  for (int i = 0; i < localCount; i++) {
    ecmcPLCDataIF * const localData = localArray_[i];
    if (localData) {
      if (localData->needsWrite()) {
        localData->write();
      }
      localData->updateAsyn(0);
    }
  }

  const int globalWriteCount = globalWriteVariableCount_;
  for (int i = 0; i < globalWriteCount; i++) {
    ecmcPLCDataIF * const globalData = globalWriteArray_[i];
    if (globalData->needsWrite()) {
      globalData->write();

      // Update globals "centrally2 in ecmcPLCMain
      // to get asyn sample rate correct.
    }
  }

  if (profileActive) profileTimes[3] = ecmcPlcProfile::Clock::now();
  ecmcPlcDiagnostic::capture(plcIndex_, [this](unsigned i) {
    return i < static_cast<unsigned>(localVariableCount_)
      ? localArray_[i]->getData() : globalArray_[i-localVariableCount_]->getData();
  });
  if (profileActive) {
    profileTimes[4] = ecmcPlcProfile::Clock::now();
    ecmcPlcProfile::record(plcIndex_, profileCommand, profileTimes);
  }
  firstScanDone_ = 1;

  return 0;
}

std::string * ecmcPLCTask::getExpr() {
  return &exprStr_;
}

std::string * ecmcPLCTask::getRawExpr() {
  return &exprStrRaw_;
}

int ecmcPLCTask::appendRawExpr(const char *exprStr) {
  if (hasDataBindings()) return ERROR_PLC_DATA_SOURCE_BOUND;
  try {
    exprStrRaw_ += exprStr;
    exprStrRaw_ += "\n";  // Add Enter
  }
  catch (const std::exception& e) {
    ecmcRtLoggerLogError("%s/%s:%d: Append of expression line failed: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           e.what(),
           ERROR_PLC_ADD_EXPR_LINE_ERROR);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_ADD_EXPR_LINE_ERROR);
  }
  newExpr_ = true;
  return 0;
}

int ecmcPLCTask::addExprLine(const char *exprStr) {
  if (hasDataBindings()) return ERROR_PLC_DATA_SOURCE_BOUND;
  try {
    exprStr_ += exprStr;
    updateAsyn();
  }
  catch (const std::exception& e) {
    ecmcRtLoggerLogError("%s/%s:%d: Append of expression line failed: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           e.what(),
           ERROR_PLC_ADD_EXPR_LINE_ERROR);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_ADD_EXPR_LINE_ERROR);
  }
  compiled_ = false;

  return 0;
}

int ecmcPLCTask::clearRawExpr() {
  if (hasDataBindings()) return ERROR_PLC_DATA_SOURCE_BOUND;
  exprStrRaw_ = "";
  return 0;
}

int ecmcPLCTask::clearExpr() {
  if (hasDataBindings()) return ERROR_PLC_DATA_SOURCE_BOUND;
  ecmcPlcDiagnostic::invalidate(plcIndex_);
  exprStr_ = "";
  updateAsyn();
  compiled_ = false;

  for (int i = 0; i < localVariableCount_; i++) {
    if (localArray_[i]) {
      delete localArray_[i];
      localArray_[i] = NULL;
    }
  }
  localVariableCount_ = 0;
  rebuildVariableAccessLists();
  return 0;
}

int ecmcPLCTask::localVarExist(const char *varName) {
  for (int i = 0; i < localVariableCount_; i++) {
    if (localArray_[i]) {
      int n = strcmp(varName, localArray_[i]->getVarName());

      if (n == 0) {
        return 1;
      }
    }
  }
  return 0;
}

int ecmcPLCTask::globalVarExist(const char *varName) {
  for (int i = 0; i < globalVariableCount_; i++) {
    if (globalArray_[i]) {
      int n = strcmp(varName, globalArray_[i]->getVarName());

      if (n == 0) {
        return 1;
      }
    }
  }
  return 0;
}

int ecmcPLCTask::validate() {
  if (exprStr_.length() == 0) {
    return 0;  // Not used.. return OK
  }

  int errorCode = compile();

  if (!compiled_ || errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Validation of PLC object failed (index %d): Not compiled (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      plcIndex_,
      errorCode);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_PLC_COMPILE_ERROR);
  }

  if (getErrorID()) {
    return getErrorID();
  }

  // Check global variables
  for (int i = 0; i < globalVariableCount_; i++) {
    if (globalArray_[i]) {
      errorCode = globalArray_[i]->validate();

      if (errorCode) {
        ecmcRtLoggerLogError(
          "%s/%s:%d: ERROR: Validation of Global PLCDataIF  %s at index %d  failed (0x%x).\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          globalArray_[i]->getVarName(),
          i,
          errorCode);
        return errorCode;
      }
    } else {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Validation of Global PLCDataIF failed. PLCDataIf NULL (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_PLC_PLC_DATA_IF_NULL);
      return ERROR_PLC_PLC_DATA_IF_NULL;
    }
  }

  // Check local variables
  for (int i = 0; i < localVariableCount_; i++) {
    if (localArray_[i]) {
      errorCode = localArray_[i]->validate();

      if (errorCode) {
        ecmcRtLoggerLogError(
          "%s/%s:%d: ERROR: Validation of Global PLCDataIF  %s at index %d  failed (0x%x).\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          localArray_[i]->getVarName(),
          i,
          errorCode);
        return errorCode;
      }
    } else {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Validation of Local PLCDataIF failed. PLCDataIf NULL (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_PLC_PLC_DATA_IF_NULL);
      return ERROR_PLC_PLC_DATA_IF_NULL;
    }
  }

  return 0;
}

int ecmcPLCTask::addAndReisterGlobalVar(ecmcPLCDataIF *dataIF) {
  if (!dataIF) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Data interface is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_PLC_DATA_IF_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_PLC_DATA_IF_NULL);
  }

  // Check if already added
  if (!globalVarExist(dataIF->getVarName())) {
    if ((globalVariableCount_ >= ECMC_MAX_PLC_VARIABLES - 1) ||
        (globalVariableCount_ < 0)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: PLC global variable count excedded. Adding %s failed (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        dataIF->getVarName(),
        ERROR_PLC_VARIABLE_COUNT_EXCEEDED);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_PLC_VARIABLE_COUNT_EXCEEDED);
    }

    if (exprtk_->addVariable(dataIF->getExprTkVarName(),
                             dataIF->getDataRef())) {
      ecmcRtLoggerLogError("%s/%s:%d: Failed to add variable %s to exprtk  (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             dataIF->getVarName(),
             ERROR_PLC_ADD_VARIABLE_FAIL);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_PLC_ADD_VARIABLE_FAIL);
    }

    globalArray_[globalVariableCount_] = dataIF;
    globalVariableCount_++;
    rebuildVariableAccessLists();
  }
  return 0;
}

double ecmcPLCTask::getSampleTime() {
  return 1 / mcuFreq_ * (skipCycles_ + 1);
}

int ecmcPLCTask::getFirstScanDone() {
  return firstScanDone_;
}

int ecmcPLCTask::parseFunctions(const char *exprStr) {
  // look for Ec function
  int errorCode = 0;

  if (!libEcLoaded_) {
    if (findEcFunction(exprStr)) {
      errorCode = loadEcLib();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  // look for Ds function
  if (!libDsLoaded_) {
    if (findDsFunction(exprStr)) {
      errorCode = loadDsLib();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  // look for Mc function
  if (!libMcLoaded_) {
    if (findMcFunction(exprStr)) {
      errorCode = loadMcLib();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  // Always load FileIO and vector support
  errorCode = loadFileIOLib();
  if (errorCode) {
    return errorCode;
  }

  // look for Misc function
  if (!libMiscLoaded_) {
    if (findMiscFunction(exprStr)) {
      errorCode = loadMiscLib();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  for (int i = 0; i < ECMC_MAX_PLUGINS; ++i) {
    if (!libPluginsLoaded_[i]) {
      if (findPluginFunction(plugins_[i], exprStr) ||
          findPluginConstant(plugins_[i], exprStr)) {
        errorCode = loadPluginLib(plugins_[i]);

        if (errorCode) {
          return errorCode;
        }
        libPluginsLoaded_[i] = 1;
      }
    }
  }

  return 0;
}

bool ecmcPLCTask::findEcFunction(const char *exprStr) {
  for (int i = 0; i < ec_cmd_count; i++) {
    if (strstr(exprStr, ecLibCmdList[i])) {
      return true;
    }
  }
  return false;
}

bool ecmcPLCTask::findMcFunction(const char *exprStr) {
  for (int i = 0; i < mc_cmd_count; i++) {
    if (strstr(exprStr, mcLibCmdList[i])) {
      return true;
    }
  }
  return false;
}

bool ecmcPLCTask::findDsFunction(const char *exprStr) {
  for (int i = 0; i < ds_cmd_count; i++) {
    if (strstr(exprStr, dsLibCmdList[i])) {
      return true;
    }
  }
  return false;
}

bool ecmcPLCTask::findFileIOFunction(const char *exprStr) {
  for (int i = 0; i < fileIO_cmd_count; i++) {
    if (strstr(exprStr, fileIOLibCmdList[i])) {
      return true;
    }
  }
  return false;
}

bool ecmcPLCTask::findMiscFunction(const char *exprStr) {
  for (int i = 0; i < misc_cmd_count; i++) {
    if (strstr(exprStr, miscLibCmdList[i])) {
      return true;
    }
  }
  return false;
}

bool ecmcPLCTask::findPluginFunction(ecmcPluginLib *plugin,
                                     const char    *exprStr) {
  if (!plugin) {
    return 0;
  }
  ecmcPluginData *data = plugin->getData();

  if (data == NULL) {
    return 0;
  }

  // Loop funcs[]
  for (int i = 0; i < ECMC_PLUGIN_MAX_PLC_FUNC_COUNT; ++i) {
    int argCount = plugin->findArgCount(data->funcs[i]);

    if (!data->funcs[i].funcName ||
        (strlen(data->funcs[i].funcName) == 0) ||
        ((argCount<0 ||
                   argCount>ECMC_PLUGIN_MAX_PLC_ARG_COUNT) &&
         (data->funcs[i].funcGenericObj == NULL))) {
      break;
    }

    if (strstr(exprStr, data->funcs[i].funcName)) {
      return true;
    }
  }

  return false;
}

bool ecmcPLCTask::findPluginConstant(ecmcPluginLib *plugin,
                                     const char    *exprStr) {
  if (!plugin) {
    return 0;
  }
  ecmcPluginData *data = plugin->getData();

  if (data == NULL) {
    return 0;
  }

  // Loop consts[]
  for (int i = 0; i < ECMC_PLUGIN_MAX_PLC_FUNC_COUNT; ++i) {
    if (!data->consts[i].constName ||
        (strlen(data->consts[i].constName) == 0)) {
      break;
    }

    if (strstr(exprStr, data->consts[i].constName)) {
      return true;
    }
  }

  return false;
}

int ecmcPLCTask::loadPluginLib(ecmcPluginLib *plugin) {
  int errorCode  = 0;
  int cmdCounter = 0;

  if (!plugin) {
    return 0;
  }
  ecmcPluginData *data = plugin->getData();

  if (data == NULL) {
    return 0;
  }

  for (int i = 0; i < ECMC_PLUGIN_MAX_PLC_FUNC_COUNT; ++i) {
    int argCount = plugin->findArgCount(data->funcs[i]);

    if (!data->funcs[i].funcName ||
        (strlen(data->funcs[i].funcName) == 0) ||
        ((argCount<0 ||
                   argCount>ECMC_PLUGIN_MAX_PLC_ARG_COUNT) &&
         (data->funcs[i].funcGenericObj == NULL))) {
      break;
    }

    if (data->funcs[i].funcGenericObj &&
        (strlen(data->funcs[i].funcName) > 0)) {
      // load generic_function_t generic func object (allow strings)
      ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                             data->funcs[i].funcGenericObj);
    } else {
      switch (argCount) {
      case 0:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg0);
        break;

      case 1:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg1);
        break;

      case 2:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg2);
        break;

      case 3:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg3);
        break;

      case 4:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg4);
        break;

      case 5:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg5);
        break;

      case 6:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg6);
        break;

      case 7:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg7);
        break;

      case 8:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg8);
        break;

      case 9:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg9);
        break;

      case 10:
        ecmcPLCTaskAddFunction(data->funcs[i].funcName,
                               data->funcs[i].funcArg10);
        break;

      default:
        break;
      }
    }
  }

  // Load constants
  for (int i = 0; i < ECMC_PLUGIN_MAX_PLC_CONST_COUNT; ++i) {
    if (!data->consts[i].constName ||
        (strlen(data->consts[i].constName) == 0)) {
      break;
    }
    errorCode = exprtk_->addConstant(data->consts[i].constName,
                                     data->consts[i].constValue);

    if (errorCode) {
      return errorCode;
    }
  }

  return 0;
}

int ecmcPLCTask::loadEcLib() {
  int errorCode  = 0;
  int cmdCounter = 0;

  ecmcPLCTaskAddFunction("ec_sdo_read", ec_sdo_read);
  ecmcPLCTaskAddFunction("ec_sdo_write", ec_sdo_write);
  ecmcPLCTaskAddFunction("ec_sdo_get_busy", ec_sdo_get_busy);
  ecmcPLCTaskAddFunction("ec_sdo_get_error", ec_sdo_get_error);
  ecmcPLCTaskAddFunction("ec_sdo_get_size", ec_sdo_get_size);
  ecmcPLCTaskAddFunction("ec_sdo_get_capacity", ec_sdo_get_capacity);
  ecmcPLCTaskAddFunction("ec_sdo_get_value", ec_sdo_get_value);
  ecmcPLCTaskAddFunction("ec_sdo_set_value", ec_sdo_set_value);
  ecmcPLCTaskAddFunction("ec_set_bit",      ec_set_bit);
  ecmcPLCTaskAddFunction("ec_clr_bit",      ec_clr_bit);
  ecmcPLCTaskAddFunction("ec_flp_bit",      ec_flp_bit);
  ecmcPLCTaskAddFunction("ec_chk_bit",      ec_chk_bit);
  ecmcPLCTaskAddFunction("ec_print_hex",    ec_print_hex);
  ecmcPLCTaskAddFunction("ec_print_bin",    ec_print_bin);
  ecmcPLCTaskAddFunction("ec_get_err",      ec_get_err);
  ecmcPLCTaskAddFunction("ec_wrt_bit",      ec_wrt_bit);
  ecmcPLCTaskAddFunction("ec_mm_cp",        ec_mm_cp);
  ecmcPLCTaskAddFunction("ec_err_rst",      ec_err_rst);
  ecmcPLCTaskAddFunction("ec_wrt_bits",     ec_wrt_bits);
  ecmcPLCTaskAddFunction("ec_chk_bits",     ec_chk_bits);
  ecmcPLCTaskAddFunction("ec_get_time",     ec_get_time);
  ecmcPLCTaskAddFunction("ec_get_last_receive_time",
                         ec_get_last_receive_time);
  ecmcPLCTaskAddFunction("ec_get_last_send_time",
                         ec_get_last_send_time);
  ecmcPLCTaskAddFunction("ec_get_slave_input_event_time",
                         ec_get_slave_input_event_time);
  ecmcPLCTaskAddFunction("ec_get_mm_type",  ec_get_mm_type);
  ecmcPLCTaskAddFunction("ec_get_mm_data",  ec_get_mm_data);
  ecmcPLCTaskAddFunction("ec_set_mm_data",  ec_set_mm_data);
  ecmcPLCTaskAddFunction("ec_get_mm_size",  ec_get_mm_size);
  ecmcPLCTaskAddFunction("ec_get_time_l32", ec_get_time_l32);
  ecmcPLCTaskAddFunction("ec_get_time_u32", ec_get_time_u32);
  ecmcPLCTaskAddFunction("ec_mm_append_to_ds",
                         ec_mm_append_to_ds);
  ecmcPLCTaskAddFunction("ec_mm_append_to_ds_scale_offset",
                         ec_mm_append_to_ds_scale_offset);
  ecmcPLCTaskAddFunction("ec_mm_push_asyn", ec_mm_push_asyn);
  ecmcPLCTaskAddFunction("ec_get_time_local_nsec",
                         ec_get_time_local_nsec);
  ecmcPLCTaskAddFunction("ec_get_time_local_sec",
                         ec_get_time_local_sec);
  ecmcPLCTaskAddFunction("ec_get_time_local_min",
                         ec_get_time_local_min);
  ecmcPLCTaskAddFunction("ec_get_time_local_hour",
                         ec_get_time_local_hour);
  ecmcPLCTaskAddFunction("ec_get_dom_state", ec_get_dom_state);
  ecmcPLCTaskAddFunction("ec_get_time_frm_src", ec_get_time_frm_src);
  ecmcPLCTaskAddFunction("ec_get_time_offset_mono", ec_get_time_offset_mono);

  if (ec_cmd_count != cmdCounter) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC Lib EC command count mismatch (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
  }
  libEcLoaded_ = 1;
  return 0;
}

int ecmcPLCTask::loadMcLib() {
  int errorCode  = 0;
  int cmdCounter = 0;

  ecmcPLCTaskAddFunction("mc_move_abs",     mc_move_abs);
  ecmcPLCTaskAddFunction("mc_move_rel",     mc_move_rel);
  ecmcPLCTaskAddFunction("mc_move_vel",     mc_move_vel);
  ecmcPLCTaskAddFunction("mc_home",         mc_home);
  ecmcPLCTaskAddFunction("mc_halt",         mc_halt);
  ecmcPLCTaskAddFunction("mc_power",        mc_power);
  ecmcPLCTaskAddFunction("mc_get_err",      ec_get_err);
  ecmcPLCTaskAddFunction("mc_reset",        mc_reset);
  ecmcPLCTaskAddFunction("mc_get_busy",     mc_get_busy);
  ecmcPLCTaskAddFunction("mc_get_homed",    mc_get_homed);
  ecmcPLCTaskAddFunction("mc_get_axis_err", mc_get_axis_err);
  ecmcPLCTaskAddFunction("mc_set_ignore_disabled_motion_cmds", mc_set_ignore_disabled_motion_cmds);
  ecmcPLCTaskAddFunction("mc_set_enable_motion_funcs",
                         mc_set_enable_motion_funcs);
  ecmcPLCTaskAddFunction("mc_move_ext_pos", mc_move_ext_pos);
  ecmcPLCTaskAddFunction("mc_home_pos",     mc_home_pos);
  ecmcPLCTaskAddFunction("mc_get_act_pos",  mc_get_act_pos);
  ecmcPLCTaskAddFunction("mc_touch_probe_arm",
                         mc_touch_probe_arm);
  ecmcPLCTaskAddFunction("mc_touch_probe_get_valid",
                         mc_touch_probe_get_valid);
  ecmcPLCTaskAddFunction("mc_get_touch_probe_pos",
                         mc_get_touch_probe_pos);
  ecmcPLCTaskAddFunction("mc_get_touch_probe_sequence",
                         mc_get_touch_probe_sequence);
  ecmcPLCTaskAddFunction("mc_touch_probe_get_time",
                         mc_touch_probe_get_time);
  ecmcPLCTaskAddFunction("mc_touch_probe_get_timestamp_raw",
                         mc_touch_probe_get_timestamp_raw);
  ecmcPLCTaskAddFunction("mc_touch_probe_get_timestamp_bits",
                         mc_touch_probe_get_timestamp_bits);
  ecmcPLCTaskAddFunction("mc_pos_compare_arm",
                         mc_pos_compare_arm);
  ecmcPLCTaskAddFunction("mc_pos_compare_cancel",
                         mc_pos_compare_cancel);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_state",
                         mc_pos_compare_get_state);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_sequence",
                         mc_pos_compare_get_sequence);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_scheduled_time",
                         mc_pos_compare_get_scheduled_time);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_lead_time",
                         mc_pos_compare_get_lead_time);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_sample_age",
                         mc_pos_compare_get_sample_age);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_position",
                         mc_pos_compare_get_position);
  ecmcPLCTaskAddFunction("mc_pos_compare_get_velocity",
                         mc_pos_compare_get_velocity);
  ecmcPLCTaskAddFunction("mc_set_prim_enc", mc_set_prim_enc);
  ecmcPLCTaskAddFunction("mc_get_prim_enc", mc_get_prim_enc);
  ecmcPLCTaskAddFunction("mc_set_axis_error", mc_set_axis_error);
  ecmcPLCTaskAddFunction("mc_set_slaved_axis_in_error", 
                         mc_set_slaved_axis_in_error);
  ecmcPLCTaskAddFunction("mc_get_enc_ready",mc_get_enc_ready);
  ecmcPLCTaskAddFunction("mc_set_act_pos",mc_set_act_pos);
  ecmcPLCTaskAddFunction("mc_mr_set_sync",mc_mr_set_sync);
  ecmcPLCTaskAddFunction("mc_mr_set_stop",mc_mr_set_stop);
  ecmcPLCTaskAddFunction("mc_mr_set_cnen",mc_mr_set_cnen);
  ecmcPLCTaskAddFunction("mc_set_enc_homed",mc_set_enc_homed);
  ecmcPLCTaskAddFunction("mc_get_enc_homed",mc_get_enc_homed);
  ecmcPLCTaskAddFunction("mc_set_traj_vel",mc_set_traj_vel);
  ecmcPLCTaskAddFunction("mc_set_traj_acc",mc_set_traj_acc);
  ecmcPLCTaskAddFunction("mc_set_traj_dec",mc_set_traj_dec);
  ecmcPLCTaskAddFunction("mc_set_traj_jerk",mc_set_traj_jerk);

  // axis Group
  ecmcPLCTaskAddFunction("mc_grp_get_enable",mc_grp_get_enable);
  ecmcPLCTaskAddFunction("mc_grp_get_any_enable",mc_grp_get_any_enable);
  ecmcPLCTaskAddFunction("mc_grp_get_enabled",mc_grp_get_enabled);
  ecmcPLCTaskAddFunction("mc_grp_get_any_enabled",mc_grp_get_any_enabled);
  ecmcPLCTaskAddFunction("mc_grp_get_busy",mc_grp_get_busy);
  ecmcPLCTaskAddFunction("mc_grp_get_any_busy",mc_grp_get_any_busy);
  ecmcPLCTaskAddFunction("mc_grp_get_any_error_id",mc_grp_get_any_error_id);
  ecmcPLCTaskAddFunction("mc_grp_set_enable",mc_grp_set_enable);
  ecmcPLCTaskAddFunction("mc_grp_set_traj_src",mc_grp_set_traj_src);
  ecmcPLCTaskAddFunction("mc_grp_set_enc_src",mc_grp_set_enc_src);
  ecmcPLCTaskAddFunction("mc_grp_reset_error",mc_grp_reset_error);
  ecmcPLCTaskAddFunction("mc_grp_set_error",mc_grp_set_error);
  ecmcPLCTaskAddFunction("mc_grp_set_slaved_axis_in_error",
                         mc_grp_set_slaved_axis_in_error);
  ecmcPLCTaskAddFunction("mc_grp_halt",mc_grp_halt);
  ecmcPLCTaskAddFunction("mc_grp_axis_in_grp",mc_grp_axis_in_grp);
  ecmcPLCTaskAddFunction("mc_grp_size",mc_grp_size);
  ecmcPLCTaskAddFunction("mc_grp_get_traj_src_ext",mc_grp_get_traj_src_ext);
  ecmcPLCTaskAddFunction("mc_grp_get_any_traj_src_ext",mc_grp_get_any_traj_src_ext);
  ecmcPLCTaskAddFunction("mc_grp_set_allow_src_change_when_enabled",
                          mc_grp_set_allow_src_change_when_enabled);
  ecmcPLCTaskAddFunction("mc_grp_mr_set_sync",mc_grp_mr_set_sync);
  ecmcPLCTaskAddFunction("mc_grp_mr_set_stop",mc_grp_mr_set_stop);
  ecmcPLCTaskAddFunction("mc_grp_mr_set_cnen",mc_grp_mr_set_cnen);
  ecmcPLCTaskAddFunction("mc_grp_set_ignore_mr_status_check_at_disable",mc_grp_set_ignore_mr_status_check_at_disable);
  ecmcPLCTaskAddFunction("mc_grp_get_any_at_fwd_limit",mc_grp_get_any_at_fwd_limit);
  ecmcPLCTaskAddFunction("mc_grp_get_any_at_bwd_limit",mc_grp_get_any_at_bwd_limit);
  ecmcPLCTaskAddFunction("mc_grp_get_any_at_limit",mc_grp_get_any_at_limit);
  ecmcPLCTaskAddFunction("mc_grp_set_slaved_axis_ilocked",mc_grp_set_slaved_axis_ilocked);
  ecmcPLCTaskAddFunction("mc_grp_set_autoenable_enable",mc_grp_set_autoenable_enable);
  ecmcPLCTaskAddFunction("mc_grp_set_autodisable_enable",mc_grp_set_autodisable_enable);
  ecmcPLCTaskAddFunction("mc_set_autoenable_enable",mc_set_autoenable_enable);
  ecmcPLCTaskAddFunction("mc_set_autodisable_enable",mc_set_autodisable_enable);
  ecmcPLCTaskAddFunction("mc_grp_set_ctrl_within_db",mc_grp_set_ctrl_within_db);
  ecmcPLCTaskAddFunction("mc_grp_get_ctrl_within_db",mc_grp_get_ctrl_within_db);
  ecmcPLCTaskAddFunction("mc_grp_get_any_ilocked",mc_grp_get_any_ilocked);
  ecmcPLCTaskAddFunction("mc_get_hw_ready",mc_get_hw_ready);
  ecmcPLCTaskAddFunction("mc_ctrl_i_reset",mc_ctrl_i_reset);

  // motion sequencer
  ecmcPLCTaskAddFunction("seq_arm",seq_arm);
  ecmcPLCTaskAddFunction("seq_set_step",seq_set_step);
  ecmcPLCTaskAddFunction("seq_get_state",seq_get_state);
  ecmcPLCTaskAddFunction("seq_get_valid",seq_get_valid);
  ecmcPLCTaskAddFunction("seq_get_armed",seq_get_armed);
  ecmcPLCTaskAddFunction("seq_get_running",seq_get_running);
  ecmcPLCTaskAddFunction("seq_get_compile_busy",seq_get_compile_busy);
  ecmcPLCTaskAddFunction("seq_get_step",seq_get_step);
  ecmcPLCTaskAddFunction("seq_get_action",seq_get_action);
  ecmcPLCTaskAddFunction("seq_get_error",seq_get_error);
  ecmcPLCTaskAddFunction("seq_get_step_count",seq_get_step_count);
  ecmcPLCTaskAddFunction("seq_get_elapsed_ms",seq_get_elapsed_ms);
  
  if (mc_cmd_count != cmdCounter) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC Lib MC command count mismatch (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
  }
  libMcLoaded_ = 1;
  return 0;
}

int ecmcPLCTask::loadDsLib() {
  int errorCode  = 0;
  int cmdCounter = 0;

  ecmcPLCTaskAddFunction("ds_append_data",  ds_append_data);
  ecmcPLCTaskAddFunction("ds_clear_data",   ds_clear_data);
  ecmcPLCTaskAddFunction("ds_get_data",     ds_get_data);
  ecmcPLCTaskAddFunction("ds_set_data",     ds_set_data);
  ecmcPLCTaskAddFunction("ds_get_buff_id",  ds_get_buff_id);
  ecmcPLCTaskAddFunction("ds_set_buff_id",  ds_set_buff_id);
  ecmcPLCTaskAddFunction("ds_get_err",      ds_get_err);
  ecmcPLCTaskAddFunction("ds_is_full",      ds_is_full);
  ecmcPLCTaskAddFunction("ds_get_size",     ds_get_size);
  ecmcPLCTaskAddFunction("ds_push_asyn",    ds_push_asyn);
  ecmcPLCTaskAddFunction("ds_get_avg",      ds_get_avg);
  ecmcPLCTaskAddFunction("ds_get_min",      ds_get_min);
  ecmcPLCTaskAddFunction("ds_get_max",      ds_get_max);
  ecmcPLCTaskAddFunction("ds_err_rst",      ds_err_rst);
  ecmcPLCTaskAddFunction("ds_append_to_ds", ds_append_to_ds);


  if (ds_cmd_count != cmdCounter) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC Lib DS command count mismatch (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
  }
  libDsLoaded_ = 1;
  return 0;
}

int ecmcPLCTask::loadMiscLib() {
  int errorCode  = 0;
  int cmdCounter = 0;

  ecmcPLCTaskAddFunction("m2m_write",     m2m_write);
  ecmcPLCTaskAddFunction("m2m_read",      m2m_read);
  ecmcPLCTaskAddFunction("m2m_stat",      m2m_stat);
  ecmcPLCTaskAddFunction("m2m_err_rst",   m2m_err_rst);
  ecmcPLCTaskAddFunction("m2m_get_err",   m2m_get_err);
  ecmcPLCTaskAddFunction("m2m_ioc_run",   m2m_ioc_run);
  ecmcPLCTaskAddFunction("m2m_ioc_ec_ok", m2m_ioc_ec_ok);
  ecmcPLCTaskAddFunction("lut_get_value", lut_get_value);
  ecmcPLCTaskAddFunction("epics_get_started", epics_get_started);
  ecmcPLCTaskAddFunction("epics_get_state", epics_get_state);
  ecmcPLCTaskAddFunction("ec_get_started", ec_get_started);
  ecmcPLCTaskAddFunction("system_get_started", system_get_started);
  
  if (misc_cmd_count != cmdCounter) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC Lib DS command count mismatch (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_LIB_CMD_COUNT_MISS_MATCH);
  }
  libMiscLoaded_ = 1;
  return 0;
}

int ecmcPLCTask::loadFileIOLib() {
  int errorCode = exprtk_->addFileIO();

  if (errorCode) {
    return errorCode;
  }
  libFileIOLoaded_ = 1;
  return errorCode;
}

int ecmcPLCTask::readStaticPLCVar(const char *varName, double *data) {
  ecmcPLCDataIF *dataIF = NULL;
  int errorCode         = findLocalVar(varName, &dataIF);

  if (errorCode || (dataIF == NULL)) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC static variable %s not found  (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           varName,
           errorCode);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }
  *data = dataIF->getData();
  return 0;
}

int ecmcPLCTask::writeStaticPLCVar(const char *varName, double data) {
  ecmcPLCDataIF *dataIF = NULL;
  int errorCode         = findLocalVar(varName, &dataIF);

  if (errorCode || (dataIF == NULL)) {
    ecmcRtLoggerLogError("%s/%s:%d: PLC static variable %s not found  (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           varName,
           errorCode);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }
  dataIF->setData(data);
  return 0;
}

int ecmcPLCTask::findLocalVar(const char *varName, ecmcPLCDataIF **outDataIF) {
  for (int i = 0; i < localVariableCount_; i++) {
    if (localArray_[i]) {
      int n = strcmp(varName, localArray_[i]->getVarName());

      if (n == 0) {
        *outDataIF = localArray_[i];
        return 0;
      }
    }
  }
  return ERROR_PLC_VARIABLE_NOT_FOUND;
}

// Check if new expression is loaded after compile
int ecmcPLCTask::getNewExpr() {
  return newExpr_;
}

int ecmcPLCTask::initAsyn(int plcIndex) {
  char  buffer[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  char *name                  = buffer;
  ecmcAsynDataItem *paramTemp = NULL;
  int chars                   = 0;

  // ECMC_PLC_EXPR_STR
  if (plcIndex < ECMC_MAX_PLCS) {
    chars = snprintf(name,
                     EC_MAX_OBJECT_PATH_CHAR_LENGTH - 1,
                     ECMC_PLC_DATA_STR "%d." ECMC_PLC_EXPR_STR,
                     plcIndex);

    if (chars >= EC_MAX_OBJECT_PATH_CHAR_LENGTH - 1) {
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_PLC_VARIABLE_NAME_TO_LONG);
    }
  } else {   // Axis PLC
    chars = snprintf(name,
                     EC_MAX_OBJECT_PATH_CHAR_LENGTH - 1,
                     ECMC_AX_STR "%d." ECMC_PLC_DATA_STR "." ECMC_PLC_EXPR_STR,
                     plcIndex - ECMC_MAX_PLCS);

    if (chars >= EC_MAX_OBJECT_PATH_CHAR_LENGTH - 1) {
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_PLC_VARIABLE_NAME_TO_LONG);
    }
  }

  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt8Array,
                                                (uint8_t *)exprStr_.c_str(),
                                                strlen(exprStr_.c_str()),
                                                ECMC_EC_S8,
                                                plcScanTimeInSecs_ * 1000, // milliseconds
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_MAIN_ASYN_CREATE_PARAM_FAIL);
  }
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->setArrayCheckSize(false);
  paramTemp->refreshParam(1, (uint8_t *)exprStr_.c_str(),
                          strlen(exprStr_.c_str()));

  asynParamExpr_ = paramTemp;
  return 0;
}

void ecmcPLCTask::updateAsyn() {
  asynParamExpr_->refreshParam(1, (uint8_t *)exprStr_.c_str(),
                               strlen(exprStr_.c_str()));
}

int ecmcPLCTask::setPluginPointer(ecmcPluginLib *plugin, int index) {
  if ((index < 0) || (index >= ECMC_MAX_PLUGINS)) {
    return ERROR_PLC_PLUGIN_INDEX_OUT_OF_RANGE;
  }

  plugins_[index] = plugin;
  return 0;
}

int ecmcPLCTask::addLib(ecmcPLCLib* lib) {
  int errorCode = 0;
  if(!lib) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC library is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_PLC_LIB_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_LIB_NULL);
  }

  try {
    functionLibs_.push_back(lib);
  }
  catch (const std::exception& e) {
    ecmcRtLoggerLogError("%s/%s:%d: Append of PLC lib failed: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           e.what(),
           ERROR_PLC_ADD_EXPR_LINE_ERROR);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_PLC_ADD_EXPR_LINE_ERROR);
  }

  for(size_t i = 0; i < lib->getFunctionCount(); i++){
    ecmcPLCLibFunc* func = lib->getFunction(i);
    if(func) {
      errorCode = exprtk_->addCompositionFunction(func->getFuncionName(),func->getExpression(),func->getParams());
      if(errorCode) {
        ecmcRtLoggerLogError("%s/%s:%d: Failed adding function: %s (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           func->getFuncionName().c_str(),
           errorCode);
        return setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_PLC_COMPILE_ERROR);
      }
    }
  }

  return 0;
}

ecmcPLCDataIF *ecmcPLCTask::findBindingVariable(const char *name) const {
  if (!name) return nullptr;
  if (strncmp(name, "static.", 7) == 0) {
    for (int i = 0; i < localVariableCount_; ++i)
      if (localArray_[i] && strcmp(name, localArray_[i]->getVarName()) == 0) return localArray_[i];
  } else if (strncmp(name, "global.", 7) == 0) {
    for (int i = 0; i < globalVariableCount_; ++i)
      if (globalArray_[i] && strcmp(name, globalArray_[i]->getVarName()) == 0) return globalArray_[i];
  }
  return nullptr;
}
