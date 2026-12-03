/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcPLCMain.h
*
*  Created on: Oct 15, 2018
*      Author: anderssandstrom
*
\*************************************************************************/

#ifndef ECMC_PLC_MAIN_H_
#define ECMC_PLC_MAIN_H_

#include "exprtkWrap.h"
#include <iostream>
#include <fstream>
#include <string>
#include <regex>
#include <unordered_map>
#include "ecmcAsynPortDriver.h"
#include "ecmcDefinitions.h"
#include "ecmcAxisBase.h"
#include "ecmcDataStorage.h"
#include "ecmcEc.h"
#include "ecmcRtLogger.h"
#include "ecmcPluginLib.h"
#include "ecmcPLCTask.h"
#include "ecmcPLCDataIF.h"
#include "ecmcPlcWriteMailbox.h"
#include "ecmcLookupTable.h"
#include <memory>

#define ERROR_PLCS_INDEX_OUT_OF_RANGE 0x20700
#define ERROR_PLCS_AXIS_INDEX_OUT_OF_RANGE 0x20701
#define ERROR_PLCS_EC_NOT_INITIALIZED 0x20702
#define ERROR_PLCS_VARIABLE_NAME_TO_LONG 0x20703
#define ERROR_PLCS_DATA_STORAGE_INDEX_OUT_OF_RANGE 0x20704
#define ERROR_PLCS_FILE_NOT_FOUND 0x20705
#define ERROR_PLCS_INVALID_VAR_NAME 0x20706
#define ERROR_PLCS_PLC_NULL 0x20707
#define ERROR_PLCS_EC_VAR_BIT_ACCESS_NOT_ALLOWED 0x20708
#define ERROR_PLCS_PLUGIN_INDEX_OUT_OF_RANGE 0x20709
#define ERROR_PLCS_PLC_INDEX_ALREADY_CREATED 0x2070A
#define ERROR_PLCS_LIB_FILE_INVALID 0x2070B


#define CHECK_PLC_RETURN_IF_ERROR(index) {\
          if (index >= ECMC_MAX_PLCS + ECMC_MAX_AXES || index < 0) {\
            ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC index out of range.\n", __FILE__, __FUNCTION__, __LINE__);\
            return ERROR_PLCS_INDEX_OUT_OF_RANGE;\
          }\
          if (!plcs_[index]) {\
            ecmcRtLoggerLogError("%s/%s:%d: ERROR: PLC object is NULL.\n", __FILE__, __FUNCTION__, __LINE__);\
            return ERROR_PLCS_PLC_NULL;\
          }\
}\

  struct Alias {
    std::string base;
    bool allow_suffix; // ax*, ax*.{drv,enc,mon,traj}, ds*, ec*.s* -> true
  };

class ecmcPLCMain : public ecmcError {
public:
  explicit ecmcPLCMain(ecmcEc             *ec,
                       double              mcuFreq,
                       ecmcAsynPortDriver *asynPortDriver);
  ~ecmcPLCMain();
  int          createPLC(int plcIndex,
                         int skipCycles);
  int          deletePLC(int plcIndex);
  std::shared_ptr<ecmcDataAccess> getSamplerDataSource(const char *name);
  int linkDataInput(int plcIndex, const char *name, int axisIndex,
                    ecmcDataLink *target, int entryIndex, int conversion);
  int linkAxisDataInput(int sourceAxis, const char *name, int axisIndex,
                        ecmcDataLink *target, int entryIndex, int conversion);
  int linkResolvedDataInput(const std::shared_ptr<ecmcDataAccess> &source,
                            int axisIndex, ecmcDataLink *target, int entryIndex,
                            int sourceAxis = -1, int bit = -1);
  int unlinkDataInput(ecmcDataLink *target, int entryIndex);
  bool hasPendingDataInputs() const {
    for (const auto &link : dataInputs_) if (link.plcIndex >= 0 && !link.installed) return true;
    return false;
  }
  bool hasDataInputs() const { return !dataInputs_.empty(); }
  bool hasDataInputProducers() const {
    for (const auto &link : dataInputs_) if (link.plcIndex >= 0) return true;
    return false;
  }
  // Membership is fixed while runtime is active; producer health is not.
  bool hasDataInputProducersForAxis(int axisIndex) const {
    return axisIndex >= 0 && axisIndex < ECMC_MAX_AXES &&
           !dataInputIndices_[axisIndex].empty();
  }
  void updateDataInputHealth(int axisIndex);
  int validateDataInputs();
  int          setAxisGroupArrayPointer(ecmcAxisGroup *grp,
                                        int index);
  int          setAxisArrayPointer(ecmcAxisBase *axis,
                                   int           index);
  int          setDataStoragePointer(ecmcDataStorage *ds,
                                     int              index);
  int          setPluginPointer(ecmcPluginLib *plugin,
                                int            index);
  int          setShm(ecmcShm shm);
  // Caller supplies a valid PLC slot (the compact runtime axis list).
  bool hasPLC(int plcIndex) const { return plcs_[plcIndex] != NULL; }
  int          execute(bool ecOK);
  int          execute(int  plcIndex,
                       bool ecOK);
  int          setExpr(int   plcIndex,
                       char *expr);
  int          parseExpr(int         plcIndex,
                         const char *exprStr);
  std::string* getExpr(int  plcIndex,
                       int *error);
  int          addExprLine(int         plcIndex,
                           const char *exprStr);
  int          appendExprLine(int         plcIndex,
                              const char *expr);
  int          loadPLCFile(int   plcIndex,
                           char *fileName);
  int          clearExpr(int plcIndex);
  int          compileExpr(int plcIndex);
  int          setEnable(int plcIndex,
                         int enable);
  int          getEnable(int  plcIndex,
                         int *enabled);
  int          setStartAfterEpics(int plcIndex,
                                  int enable);
  int          getStartAfterEpics(int  plcIndex,
                                  int *enabled);
  int          getCompiled(int  plcIndex,
                           int *compiled);
  int          getCompiled(int plcIndex);

  int          readStaticPLCVar(int         plcIndex,
                                const char *varName,
                                double     *data);
  int          writeStaticPLCVar(int         plcIndex,
                                 const char *varName,
                                 double      data);
  ecmcPlcWrite::Mailbox plcWriteMailbox;
  bool onlinePlcWrites = false; // configuration only
  int submitOnlinePlcWrite(int plcIndex, const char* name, double value, int token);
  int          validate();
  int          validate(int plcIndex);
  int          getErrorID();
  bool         getError();
  void         errorReset();
  ecmcPLCTask* getPLCTaskForAxis(int axisId);
  int          addLib(int plcIndex, ecmcPLCLib* lib);


private:
  void         initVars();
  int          createNewGlobalDataIF(char              *varName,
                                     ecmcDataSourceType dataSource,
                                     ecmcPLCDataIF    **outDataIF);
  int          createAndRegisterNewDataIF(int                plcIndex,
                                          char              *varName,
                                          ecmcDataSourceType dataSource);
  int          getAxisIndex(char *varName);
  int          getDsIndex(char *varName);
  int          addPLCDefaultVariables(int plcIndex,
                                      int skipCycles);
  int          addPLCDefaultVariable(int             plcIndex,
                                     const char     *suffix,
                                     ecmcPLCDataIF **dataIFOut);
  int          addMainDefaultVariables();
  int          updateAllScanTimeVars();
  int          updateAllScanTimeVars(int plcIndex);
  int          parseAxis(int         plcIndex,
                         const char *exprStr);
  int          parseEC(int         plcIndex,
                       const char *exprStr);
  int          parseStatic(int         plcIndex,
                           const char *exprStr);
  int          parseGlobal(int         plcIndex,
                           const char *exprStr);
  int          parsePLC(int         plcIndex,
                        const char *exprStr);
  int          parseDataStorage(int         plcIndex,
                                const char *exprStr);
  int          parseFunctions(int         plcIndex,
                              const char *exprStr);
  int          findGlobalDataIF(const char     *varName,
                                ecmcPLCDataIF **outDataIF);
  int          getPLCErrorID();
  int          plcVarNameValid(const char *plcVar);
  std::string  substituteWithSuffix(
                const std::string& src,
                const std::unordered_map<std::string,Alias>& aliases);
  std::unordered_map<std::string,Alias>
               parseVarBlock(const std::string& src,
                std::string& src_without_var_block);
  bool         isExpandableBase(const std::string& rhs);
  void         trimInplace(std::string& s);

  struct DataInputLink {
    ecmcDataLink *target;
    std::shared_ptr<ecmcDataAccess> previous;
    ecmcDataAccess source;
    std::shared_ptr<ecmcDataAccess> installed;
    std::shared_ptr<int> health;
    int previousBit;
    int entryIndex;
    int axisIndex;
    int plcIndex;
    int sourceAxis = -1;
    std::string variable; // Pending PLC name; resolved only during final validation.
    int conversion = 0;
  };
  std::vector<DataInputLink> dataInputs_;
  std::vector<size_t> dataInputIndices_[ECMC_MAX_AXES];
  int          globalVariableCount_;

  void rebuildStandalonePlcList();
  int standalonePlcIds_[ECMC_MAX_PLCS] = {};
  int standalonePlcCount_ = 0;

  // Standalone PLCs followed by one slot per axis.
  ecmcPLCTask *plcs_[ECMC_MAX_PLCS + ECMC_MAX_AXES];
  ecmcAxisBase *axes_[ECMC_MAX_AXES];
  ecmcAxisGroup *axisGrp_[ECMC_MAX_AXES];
  ecmcDataStorage *ds_[ECMC_MAX_DATA_STORAGE_OBJECTS];

  ecmcEc *ec_;
  ecmcAsynPortDriver *asynPortDriver_;
  ecmcPLCDataIF *plcEnable_[ECMC_MAX_PLCS + ECMC_MAX_AXES];
  ecmcPLCDataIF *plcError_[ECMC_MAX_PLCS + ECMC_MAX_AXES];
  ecmcPLCDataIF *plcFirstScan_[ECMC_MAX_PLCS + ECMC_MAX_AXES];
  int plcStartAfterEpics_[ECMC_MAX_PLCS + ECMC_MAX_AXES];
  ecmcPLCDataIF *globalDataArray_[ECMC_MAX_PLC_VARIABLES];
  ecmcPLCDataIF *ecStatus_;
  double mcuFreq_;
  ecmcPluginLib *plugins_[ECMC_MAX_PLUGINS];
  ecmcShm shm_;
};


#endif  /* ECMC_PLC_MAIN_H_ */
