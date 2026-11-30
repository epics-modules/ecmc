/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcEthercat.cpp
*
*  Created on: Jan 10, 2019
*      Author: anderssandstrom
*
\*************************************************************************/

#include "ecmcOctetIF.h"        // Log Macros
#include "ecmcErrorsList.h"
#include "ecmcDefinitions.h"
#include "ecmcRtLogger.h"

#include "ecmcEthercat.h"
#include "ecmcEc.h"
#include "ecmcEcPdo.h"
#include "ecmcEcSlave.h"
#include "ecmcEcSyncManager.h"
#include "ecmcEcEntry.h"

#include "ecmcGlobalsExtern.h"
#include "ecmcIoConfig.h"

#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>

#define ecmcRtLoggerLogWarning(...) \
  ECMC_RT_LOG_WARNING_SOURCE(ECMC_RT_LOG_SOURCE_ETHERCAT, -1, __VA_ARGS__)

int ecSetMaster(int masterIndex) {
  if (appModeCmd != ECMC_MODE_CONFIG || appModeStat != ECMC_MODE_CONFIG)
    return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;
  if (ecmcFindSimulation(masterIndex)) {
    sampleRateChangeAllowed = 0;
    ecmcSelectIoConfiguration(masterIndex);
    return 0;
  }

  LOGINFO4("%s/%s:%d masterIndex=%d \n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           masterIndex);

  // Sample rate fixed
  sampleRateChangeAllowed = 0;
  int errorCode = ec->init(masterIndex);

  if (errorCode) {
    return errorCode;
  }
  ecmcSelectIoConfiguration(masterIndex);
  return 0;
}

int ecResetMaster(int masterIndex) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    simulation->setHealthy(true); return 0;
  }

  LOGINFO4("%s/%s:%d master index=%d \n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           masterIndex);

  /// todo  master index not used. Only there for future use.
  if (ec->getMasterIndex() != masterIndex) {
    return ERROR_MAIN_EC_INDEX_OUT_OF_RANGE;
  }

  return ec->reset();
}

int ecResetError() {
  if (auto *simulation = ecmcSelectedSimulation()) {
    simulation->setHealthy(true); return 0;
  }

  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);

  ec->errorReset();
  return 0;
}

int ecAddSlave(uint16_t alias,
               uint16_t position,
               uint32_t vendorId,
               uint32_t productCode) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addDevice(alias, position, vendorId, productCode);
  }

  LOGINFO4("%s/%s:%d alias=%d position=%d vendor_id=%d product_code=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           alias,
           position,
           vendorId,
           productCode);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int errorCode = ec->addSlave(alias, position, vendorId, productCode);
  return errorCode < 0 ? -errorCode : 0;
}

int ecSlaveConfigDC(
  int      slaveBusPosition,
  uint16_t assignActivate,   /**< AssignActivate word. */
  uint32_t sync0Cycle,   /**< SYNC0 cycle time [ns]. */
  int32_t  sync0Shift,  /**< SYNC0 shift time [ns]. */
  uint32_t sync1Cycle,   /**< SYNC1 cycle time [ns]. */
  int32_t  sync1Shift /**< SYNC1 shift time [ns]. */) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "dc", {assignActivate, sync0Cycle, sync0Shift, sync1Cycle, sync1Shift});
  }

  LOGINFO4(
    "%s/%s:%d position=%d assign_active=%x sync0_cycle=%d sync0_shift=%d sync1_cycle=%d sync1_shift=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slaveBusPosition,
    assignActivate,
    sync0Cycle,
    sync0Shift,
    sync1Cycle,
    sync1Shift);

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->configDC(assignActivate,
                         sync0Cycle,
                         sync0Shift,
                         sync1Cycle,
                         sync1Shift);
}

int ecSetSlaveTimingOverride(int slaveBusPosition,
                             int direction,
                             int32_t cycleOffset,
                             int32_t eventOffsetNs,
                             uint32_t uncertaintyNs) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "timingOverride." + std::to_string(direction), {cycleOffset, eventOffsetNs, uncertaintyNs});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);
  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }
  if (direction != EC_DIR_OUTPUT && direction != EC_DIR_INPUT) {
    return ERROR_EC_MAIN_INVALID_SLAVE_INDEX;
  }
  return slave->setTimingOverride(static_cast<ec_direction_t>(direction),
                                  cycleOffset,
                                  eventOffsetNs,
                                  uncertaintyNs);
}

int ecSetSlaveTimingSource(int slaveBusPosition,
                           int direction,
                           int source) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "timingSource." + std::to_string(direction), {source});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);
  if (!slave ||
      (direction != EC_DIR_OUTPUT && direction != EC_DIR_INPUT) ||
      source < static_cast<int>(ecmcEcTimingSource::CYCLE_ONLY) ||
      source > static_cast<int>(ecmcEcTimingSource::SYNC1_DERIVED)) {
    return ERROR_EC_MAIN_INVALID_SLAVE_INDEX;
  }
  return slave->setTimingSource(static_cast<ec_direction_t>(direction),
                                static_cast<ecmcEcTimingSource>(source));
}

int ecSetSlaveTimingUpdateDivisor(int slaveBusPosition,
                                  int direction,
                                  uint32_t updateDivisor) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "timingDivisor." + std::to_string(direction), {updateDivisor});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);
  if (!slave || !updateDivisor ||
      (direction != EC_DIR_OUTPUT && direction != EC_DIR_INPUT)) {
    return ERROR_EC_MAIN_INVALID_SLAVE_INDEX;
  }
  return slave->setTimingUpdateDivisor(
    static_cast<ec_direction_t>(direction), updateDivisor);
}

int ecLinkSlaveTimingTimestamp(int slaveBusPosition,
                               int direction,
                               const char *entryId,
                               int bits,
                               int32_t correctionNs) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);
  if (!slave || !entryId ||
      (direction != EC_DIR_OUTPUT && direction != EC_DIR_INPUT) ||
      (bits != 32 && bits != 64)) {
    return ERROR_EC_MAIN_INVALID_SLAVE_INDEX;
  }
  return slave->linkTimingTimestamp(static_cast<ec_direction_t>(direction),
                                    entryId, bits, correctionNs);
}

int ecSetSlaveNeedSDOSettings(int slaveBusPosition, int ch, int need) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "needSDO." + std::to_string(ch), {need});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->setNeedSDOSettings(ch, need);
}

int ecSetSlaveSDOSettingsDone(int slaveBusPosition, int ch,  int done) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "doneSDO." + std::to_string(ch), {done});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->setSDOSettingsDone(ch, done);
}

int ecSetSlaveEnableSDOCheck(int slaveBusPosition, int enable) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "enableSDOCheck", {enable});
  }

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->setEnableSDOCheck(enable);
}

int ecSelectReferenceDC(int masterIndex, int slaveBusPosition) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "referenceDC", {masterIndex, slaveBusPosition});
  }

  LOGINFO4("%s/%s:%d master=%d position=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           masterIndex,
           slaveBusPosition);

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->selectAsReferenceDC();
}

// Old syntax still supported
int ecAddEntryComplete(
  uint16_t position,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  uint8_t  bits,
  char    *entryIDString,
  int      signedValue
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addEntry(position, vendorId, productCode, direction, syncMangerIndex, pdoIndex, entryIndex, entrySubIndex, getEcDataType(bits, signedValue), entryIDString, true);
  }

  std::string id = entryIDString;

  LOGINFO4(
    "%s/%s:%d slave=%d vendor=%d productcode=%d direction=%d sm=%d pdoindex=%d entry_index=%d entry_subindex=%d bits=%d id=%s,signed=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    position,
    vendorId,
    productCode,
    direction,
    syncMangerIndex,
    pdoIndex,
    entryIndex,
    entrySubIndex,
    bits,
    entryIDString,
    signedValue);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  // Old syntax only vaid for integers use "Cfg.EcAddEntry()" for double, real
  ecmcEcDataType dataType = getEcDataType(bits, signedValue);

  return ec->addEntry(position,
                      vendorId,
                      productCode,
                      (ec_direction_t)direction,
                      syncMangerIndex,
                      pdoIndex,
                      entryIndex,
                      entrySubIndex,
                      dataType,
                      id,
                      1); // Update in realtime as default
}

// New syntax
int ecAddEntry(
  uint16_t position,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  int      updateInRealtime
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addEntry(position, vendorId, productCode, direction, syncMangerIndex, pdoIndex, entryIndex, entrySubIndex, getEcDataTypeFromStr(datatype), entryIDString, updateInRealtime);
  }

  std::string id = entryIDString;

  LOGINFO4(
    "%s/%s:%d slave=%d vendor=%d productcode=%d direction=%d sm=%d pdoindex=%d entry_index=%d entry_subindex=%d datatype=%s id=%s rt=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    position,
    vendorId,
    productCode,
    direction,
    syncMangerIndex,
    pdoIndex,
    entryIndex,
    entrySubIndex,
    entryIDString,
    datatype,
    updateInRealtime);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  return ec->addEntry(position,
                      vendorId,
                      productCode,
                      (ec_direction_t)direction,
                      syncMangerIndex,
                      pdoIndex,
                      entryIndex,
                      entrySubIndex,
                      dt,
                      id,
                      updateInRealtime);
}

int ecAddEntryFixed(
  uint16_t position,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  int      updateInRealtime
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addEntry(position, vendorId, productCode, direction, syncMangerIndex, pdoIndex, entryIndex, entrySubIndex, getEcDataTypeFromStr(datatype), entryIDString, updateInRealtime);
  }

  std::string id = entryIDString;

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  return ec->addEntry(position,
                      vendorId,
                      productCode,
                      (ec_direction_t)direction,
                      syncMangerIndex,
                      pdoIndex,
                      entryIndex,
                      entrySubIndex,
                      dt,
                      id,
                      updateInRealtime,
                      true);
}

int ecAddEntryFixedPos(
  uint16_t position,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  unsigned int entryPosition,
  int      updateInRealtime
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addEntry(position, vendorId, productCode, direction, syncMangerIndex, pdoIndex, entryIndex, entrySubIndex, getEcDataTypeFromStr(datatype), entryIDString, updateInRealtime);
  }

  std::string id = entryIDString;

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  return ec->addEntry(position,
                      vendorId,
                      productCode,
                      (ec_direction_t)direction,
                      syncMangerIndex,
                      pdoIndex,
                      entryIndex,
                      entrySubIndex,
                      dt,
                      id,
                      updateInRealtime,
                      true,
                      true,
                      entryPosition);
}

int ecAddEntryAlias(
  uint16_t slaveBusPosition,
  char    *entryIDString,
  char    *aliasIDString
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addAlias(slaveBusPosition, entryIDString, aliasIDString);
  }

  std::string id = entryIDString;
  std::string alias = aliasIDString;

  LOGINFO4(
    "%s/%s:%d slave=%d id=%s alias=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slaveBusPosition,
    entryIDString,
    aliasIDString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addEntryAlias(slaveBusPosition, id, alias);
}

int ecAddEntryAliasByPath(
  char *entryPath,
  char *aliasIDString
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    int masterId = -1, slaveIndex = -1, bitIndex = -1;
    char entryId[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
    int error = parseEcPath(entryPath, &masterId, &slaveIndex, entryId, &bitIndex);
    if (error) return error;
    if (slaveIndex < 0) return ERROR_MAIN_EC_SLAVE_NULL;
    if (bitIndex >= 0) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    if (masterId != simulation->id()) return ERROR_MAIN_EC_INDEX_OUT_OF_RANGE;
    return simulation->addAlias(slaveIndex, entryId, aliasIDString);
  }

  LOGINFO4(
    "%s/%s:%d entryPath=%s alias=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    entryPath,
    aliasIDString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int  masterId   = -1;
  int  slaveIndex = -1;
  char entryId[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  int  bitIndex = -1;

  int errorCode =
    parseEcPath(entryPath, &masterId, &slaveIndex, entryId, &bitIndex);

  if (errorCode) {
    return errorCode;
  }

  if (slaveIndex < 0) {
    return ERROR_MAIN_EC_SLAVE_NULL;
  }

  if (bitIndex >= 0) {
    return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
  }

  if (masterId != ec->getMasterIndex()) {
    return ERROR_MAIN_EC_INDEX_OUT_OF_RANGE;
  }

  std::string id = entryId;
  std::string alias = aliasIDString;
  return ec->addEntryAlias(slaveIndex, id, alias);
}

static int findEntryByPath(char *entryPath, ecmcEcEntry **entry) {
  int masterId = -1;
  int slavePosition = -1;
  int bitIndex = -1;
  char entryId[EC_MAX_OBJECT_PATH_CHAR_LENGTH];

  int errorCode =
    parseEcPath(entryPath, &masterId, &slavePosition, entryId, &bitIndex);
  if (errorCode) {
    return errorCode;
  }

  if (bitIndex >= 0) {
    return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
  }

  if (masterId != ec->getMasterIndex()) {
    return ERROR_MAIN_EC_INDEX_OUT_OF_RANGE;
  }

  ecmcEcSlave *slave = slavePosition >= 0 ?
    ec->findSlave(slavePosition) : ec->getSlave(slavePosition);
  if (!slave) {
    return ERROR_MAIN_EC_SLAVE_NULL;
  }

  *entry = slave->findEntry(entryId);
  return *entry ? 0 : ERROR_MAIN_EC_ENTRY_NULL;
}

int ecAddEntryCyclicWrite(char *toEntryPath,
                          char *fromEntryPath,
                          int force) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  if (!ec->getInitDone()) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcEntry *toEntry = NULL;
  ecmcEcEntry *fromEntry = NULL;
  int errorCode = findEntryByPath(toEntryPath, &toEntry);
  if (errorCode) {
    return errorCode;
  }

  errorCode = findEntryByPath(fromEntryPath, &fromEntry);
  if (errorCode) {
    return errorCode;
  }

  return ec->addCyclicEntryWrite(toEntry, fromEntry, force != 0);
}

int ecReportEntryCyclicWrites() {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  return ec->reportCyclicEntryWrites();
}

int ecGetEntryCyclicWriteFlags(const void *data, int *copyBits) {
  if (ecmcSelectedSimulation()) {
    if (copyBits) *copyBits = 0;
    return 0;
  }

  if (!ec) {
    if (copyBits) {
      *copyBits = 0;
    }
    return 0;
  }
  return ec->getCyclicEntryWriteFlags(data, copyBits);
}

int ecAddSimEntry(
  int position,  char *entryIDString, char *datatype, uint64_t value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *device = simulation->findDevice(position);
    if (!device) return ERROR_MAIN_EC_SLAVE_NULL;
    int error = simulation->addEntry(position, device->vendor, device->product, 1, 0, 0, 0, 0,
      getEcDataTypeFromStr(datatype), entryIDString, true);
    if (!error) simulation->findEntry(position, entryIDString)->value = value;
    return error;
  }

  std::string id = entryIDString;

  LOGINFO4(
    "%s/%s:%d slave=%d datatype=%s id=%s value=%" PRIu64 "\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    position,
    entryIDString,
    datatype,
    value);

  if (!ec->getInitDone() && (position != -1)) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  return ec->addSimEntry(position,id,dt,value);
}

int ecAddSimEntryGlobal(char *entryIDString, char *datatype, uint64_t value) {


  return ecAddSimEntry(-1, entryIDString, datatype, value);
}

int ecSetEntryUpdateInRealtime(
  uint16_t slavePosition,
  char    *entryIDString,
  int      updateInRealtime
  ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *entry = simulation->findEntry(slavePosition, entryIDString);
    if (!entry) return ERROR_MAIN_EC_ENTRY_NULL;
    entry->realtime = updateInRealtime != 0;
    return 0;
  }

  LOGINFO4("%s/%s:%d slave=%d id=%s updateInRealtime=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition,
           entryIDString,
           updateInRealtime);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcSlave *slave = NULL;

  if (slavePosition >= 0) {
    slave = ec->findSlave(slavePosition);
  } else {    // simulation slave
    slave = ec->getSlave(slavePosition);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string sEntryID = entryIDString;

  ecmcEcEntry *entry = slave->findEntry(sEntryID);

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return entry->setUpdateInRealtime(updateInRealtime);
}

// New syntax with datatype
int ecAddMemMapDT(
  char  *ecPath,
  size_t byteSize,
  int    direction,
  char  *dataType,
  char  *memMapIDString
  ) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  LOGINFO4(
    "%s/%s:%d startEntryID=%s byteSize=%zu, direction=%d dataType=%s entryId=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    ecPath,
    byteSize,
    direction,
    dataType,
    memMapIDString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int  masterId   = -1;
  int  slaveIndex = -1;
  char alias[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  int  bitIndex = -1;

  int errorCode =
    parseEcPath(ecPath, &masterId, &slaveIndex, alias, &bitIndex);

  if (errorCode) {
    return errorCode;
  }

  std::string memMapId     = memMapIDString;
  std::string startEntryId = alias;
  ecmcEcDataType dt        = getEcDataTypeFromStr(dataType);

  return ec->addMemMap(slaveIndex, startEntryId, byteSize,
                       (ec_direction_t)direction, dt, memMapId);
}

// New syntax with datatype
int ecAddDataDT(
  char  *ecPath,
  size_t entryByteOffset,
  size_t entryBitOffset,
  int    direction,
  char  *dataType,
  char  *idString
  ) {
  auto *simulation = ecmcSelectedSimulation();
  LOGINFO4(
    "%s/%s:%d startEntryID=%s entryByteOffset=%zu, entryBitOffset=%zu, direction=%d dataType=%s entryId=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    ecPath,
    entryByteOffset,
    entryBitOffset,
    direction,
    dataType,
    idString);

  if (!simulation && !ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int  masterId   = -1;
  int  slaveIndex = -1;
  char alias[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  int  bitIndex = -1;

  int errorCode =
    parseEcPath(ecPath, &masterId, &slaveIndex, alias, &bitIndex);

  if (errorCode) {
    return errorCode;
  }

  if (simulation) {
    if (bitIndex >= 0) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    if (masterId != simulation->id()) return ERROR_MAIN_EC_INDEX_OUT_OF_RANGE;
    return simulation->addDataItem(slaveIndex, alias, entryByteOffset,
                                   entryBitOffset, direction,
                                   getEcDataTypeFromStr(dataType), idString);
  }

  std::string Id           = idString;
  std::string startEntryId = alias;
  ecmcEcDataType dt        = getEcDataTypeFromStr(dataType);

  return ec->addDataItem(slaveIndex,
                         startEntryId,
                         entryByteOffset,
                         entryBitOffset,
                         (ec_direction_t)direction,
                         dt, Id);
}

int ecAddSdoAsync(
  uint16_t slaveBusPosition,
  uint16_t index,
  uint8_t  subIndex,
  char    *datatype,
  char    *idString) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addSDOAsync(slaveBusPosition, index, subIndex,
                                   getEcDataTypeFromStr(datatype), idString);
  }

  std::string id = idString;

  LOGINFO4(
    "%s/%s:%d slave=%d index=%d subindex=%d datatype=%s id=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slaveBusPosition,
    index,
    subIndex,
    datatype,
    idString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  return ec->addSDOAsync(slaveBusPosition,
                         index,
                         subIndex,
                         dt,
                         id);
}

int ecAddSdoAsyncArray(int slaveBusPosition, int index, int subIndex,
                       int byteSize, const char *idString) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->addSDOAsync(slaveBusPosition, index, subIndex,
                                   ECMC_EC_U8, idString,
                                   static_cast<size_t>(byteSize));
  }

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;
  if (slaveBusPosition < 0 || slaveBusPosition > 0xffff ||
      index < 0 || index > 0xffff || subIndex < 0 || subIndex > 0xff ||
      byteSize <= 0 || byteSize > ECMC_SDO_ASYNC_MAX_BYTES ||
      !idString || !idString[0]) {
    return ERROR_EC_SDO_ASYNC_SIZE;
  }
  return ec->addSDOAsync(slaveBusPosition, index, subIndex, ECMC_EC_U8,
                         idString, static_cast<size_t>(byteSize));
}

// Legacy syntax support
int ecAddMemMap(
  uint16_t startEntryBusPosition,
  char    *startEntryIDString,
  size_t   byteSize,
  int      direction,
  char    *memMapIDString
  ) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  std::string memMapId     = memMapIDString;
  std::string startEntryId = startEntryIDString;

  LOGINFO4(
    "%s/%s:%d startEntryBusPosition=%d, startEntryID=%s byteSize=%zu, direction=%d entryId=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    startEntryBusPosition,
    startEntryIDString,
    byteSize,
    direction,
    memMapIDString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addMemMap(startEntryBusPosition, startEntryId, byteSize,
                       (ec_direction_t)direction, ECMC_EC_NONE, memMapId);
}

int ecGetMemMapId(char *memMapIDString, int *id) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  std::string memMapId = memMapIDString;

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int idLocal = ec->findMemMapId(memMapId);

  *id =  idLocal;

  return 0;
}

int ecAddPdo(int slaveIndex, int syncManager, uint16_t pdoIndex) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(simulation->positionByIndex(slaveIndex), "pdo." + std::to_string(syncManager) + "." + std::to_string(pdoIndex), {pdoIndex});
  }

  LOGINFO4("%s/%s:%d slave=%d sm=%d pdo_index=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveIndex,
           syncManager,
           pdoIndex);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  if (ec->getSlave(slaveIndex) == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  if (ec->getSlave(slaveIndex)->getSyncManager(syncManager) ==
      NULL) return ERROR_MAIN_EC_SM_NULL;

  return ec->getSlave(slaveIndex)->getSyncManager(syncManager)->addPdo(pdoIndex);
}

int ecAddSyncManager(int slaveIndex, int direction, uint8_t syncMangerIndex) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(simulation->positionByIndex(slaveIndex), "syncManager." + std::to_string(syncMangerIndex), {direction});
  }

  LOGINFO4("%s/%s:%d slave=%d direction=%d sm_index=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveIndex,
           direction,
           syncMangerIndex);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  if (ec->getSlave(slaveIndex) == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  return ec->getSlave(slaveIndex)->addSyncManager((ec_direction_t)direction,
                                                  syncMangerIndex);
}

int ecAddSdo(uint16_t slavePosition,
             uint16_t sdoIndex,
             uint8_t  sdoSubIndex,
             uint32_t value,
             int      byteSize) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (byteSize < 1 || byteSize > 4) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    return simulation->setObject(slavePosition, sdoIndex, sdoSubIndex, &value, byteSize);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_subindex=%d value=0x%x bytesize=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    value,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addSDOWrite(slavePosition,
                         sdoIndex,
                         sdoSubIndex,
                         value,
                         byteSize);
}

int ecAddSdoDT(uint16_t slavePosition,
               uint16_t sdoIndex,
               uint8_t  sdoSubIndex,
               char    *valueString,
               char    *datatype) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setObjectTyped(slavePosition, sdoIndex, sdoSubIndex, getEcDataTypeFromStr(datatype), valueString);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_subindex=%d value=%s datatype=%s\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    valueString,
    datatype);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcDataType dt = getEcDataTypeFromStr(datatype);

  if (dt == ECMC_EC_NONE) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: SDO object 0x%x:%x at slave position %d: Write failed, data type invalid (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      sdoIndex,
      sdoSubIndex,
      slavePosition,
      ERROR_EC_SDO_DATATYPE_ERROR);
    return ERROR_EC_SDO_DATATYPE_ERROR;
  }

  return ec->addSDOWriteDT(slavePosition,
                           sdoIndex,
                           sdoSubIndex,
                           valueString,
                           dt);
}

int ecAddSdoComplete(uint16_t    slavePosition,
                     uint16_t    sdoIndex,
                     const char *valueBuffer,
                     int         byteSize) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setObjectHex(slavePosition, sdoIndex, 0, valueBuffer, byteSize);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d value=%s bytesize=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    valueBuffer,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addSDOWriteComplete(slavePosition,
                                 sdoIndex,
                                 valueBuffer,
                                 byteSize);
}

int ecAddSdoBuffer(uint16_t    slavePosition,
                   uint16_t    sdoIndex,
                   uint8_t     sdoSubIndex,
                   const char *valueBuffer,
                   int         byteSize) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setObjectHex(slavePosition, sdoIndex, sdoSubIndex, valueBuffer, byteSize);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_sub_index=%d value=%s bytesize=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    valueBuffer,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addSDOWriteBuffer(slavePosition,
                               sdoIndex,
                               sdoSubIndex,
                               valueBuffer,
                               byteSize);
}

int ecWriteSdo(uint16_t slavePosition,
               uint16_t sdoIndex,
               uint8_t  sdoSubIndex,
               uint32_t value,
               int      byteSize) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (byteSize < 1 || byteSize > 4) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    return simulation->setObject(slavePosition, sdoIndex, sdoSubIndex, &value, byteSize);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_subindex=%d value=%d bytesize=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    value,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int allowOffline = 0;
  int errorCode    = ec->getDomAllowOffline(&allowOffline);

  if (errorCode) {
    return errorCode;
  }

  errorCode = ec->writeSDO(slavePosition,
                           sdoIndex,
                           sdoSubIndex,
                           value,
                           byteSize);

  if (allowOffline && errorCode) {
    ecmcRtLoggerLogWarning(
      "%s/%s:%d: WARNING: SDO write failed. Slave allowed to be offline.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__);
    return 0;  // allowed to be offline
  }

  return errorCode;
}

/*int ecWriteSdoComplete(uint16_t slavePosition,
                       uint16_t sdoIndex,
                       uint32_t value,
                       int      byteSize) {
  LOGINFO4("%s/%s:%d slave_position=%d sdo_index=%d value=0x%x bytesize=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition,
           sdoIndex,
           value,
           byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->writeSDOComplete(slavePosition, sdoIndex, value, byteSize);
}*/
int ecSetDomAllowOffline(int allow) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "domainOffline", {allow});
  }

  LOGINFO4("%s/%s:%d allow=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           allow);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->setDomAllowOffline(allow);
}

int ecSetEcAllowOffline(int allow) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "masterOffline", {allow});
  }

  LOGINFO4("%s/%s:%d allow=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           allow);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->setEcAllowOffline(allow);
}

int ecAddDomain(int rateCycles, int offsetCycles) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "domain." + std::to_string(rateCycles) + "." + std::to_string(offsetCycles), {rateCycles, offsetCycles});
  }

  LOGINFO4("%s/%s:%d rateCycles=%d, offsetCycles=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           rateCycles,
           offsetCycles);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->addDomain(rateCycles, offsetCycles);
}

int ecReadSdo(uint16_t  slavePosition,
              uint16_t  sdoIndex,
              uint8_t   sdoSubIndex,
              int       byteSize,
              uint32_t *value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!value || byteSize < 1 || byteSize > 4) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    *value = 0;
    return simulation->getObject(slavePosition, sdoIndex, sdoSubIndex, value, byteSize);
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_subindex=%d bytesize=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->readSDO(slavePosition, sdoIndex, sdoSubIndex, byteSize, value);
}

int ecVerifySdo(uint16_t slavePosition,
                uint16_t sdoIndex,
                uint8_t  sdoSubIndex,
                uint32_t verValue,
                int      byteSize
                ) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (byteSize < 1 || byteSize > 4) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    uint32_t readValue = 0;
    int error = simulation->getObject(slavePosition, sdoIndex, sdoSubIndex, &readValue, byteSize);
    return error ? error : readValue == verValue ? 0 : ERROR_MAIN_EC_SDO_VERIFICATION_FAIL;
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d sdo_index=%d sdo_subindex=%d bytesize=%d verValue=0x%x\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    sdoIndex,
    sdoSubIndex,
    byteSize,
    verValue);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  uint32_t readValue = 0;
  int errorCode      = ec->readSDO(slavePosition,
                                   sdoIndex,
                                   sdoSubIndex,
                                   byteSize,
                                   &readValue);

  if (errorCode) {
    return errorCode;
  }

  if (readValue != verValue) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Verification of SDO failed (%u != %u) (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           readValue,
           verValue,
           ERROR_MAIN_EC_SDO_VERIFICATION_FAIL);
    return ERROR_MAIN_EC_SDO_VERIFICATION_FAIL;
  }

  return 0;
}

int ecReadSoE(uint16_t slavePosition,  /**< Slave position. */
              uint8_t  driveNo,       /**< Drive number. */
              uint16_t idn,       /**< SoE IDN (see ecrt_slave_config_idn()). */
              size_t   byteSize,       /**< Size of data to write. */
              uint8_t *value       /**< Pointer to data to write. */
              ) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d drive no=%d idn=%u bytesize=%zu\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    driveNo,
    idn,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->readSoE(slavePosition, driveNo, idn, byteSize, value);
}

int ecWriteSoE(uint16_t slavePosition,  /**< Slave position. */
               uint8_t  driveNo,      /**< Drive number. */
               uint16_t idn,      /**< SoE IDN (see ecrt_slave_config_idn()). */
               size_t   byteSize,      /**< Size of data to write. */
               uint8_t *value      /**< Pointer to data to write. */
               ) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  LOGINFO4(
    "%s/%s:%d slave_position=%d drive no=%d idn=%u bytesize=%zu\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    slavePosition,
    driveNo,
    idn,
    byteSize);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->writeSoE(slavePosition, driveNo, idn, byteSize, value);
}

int ecSlaveConfigWatchDog(int slaveBusPosition,
                          int watchdogDivider,
                          int watchdogIntervals) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "watchdog", {watchdogDivider, watchdogIntervals});
  }

  LOGINFO4("%s/%s:%d position=%d, watchdogDivider=%d watchdogIntervals=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveBusPosition,
           watchdogDivider,
           watchdogIntervals);

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  return slave->setWatchDogConfig(watchdogDivider, watchdogIntervals);
}

int readEcMemMap(const char *memMapIDString,
                 uint8_t    *data,
                 size_t      bytesToRead,
                 size_t     *bytesRead) {
  LOGINFO4("%s/%s:%d alias=%s bytesToRead=%zu\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           memMapIDString,
           bytesToRead);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcMemMap *memMap = ec->findMemMap(memMapIDString);

  if (!memMap) {
    return ERROR_MAIN_MEM_MAP_NULL;
  }

  return memMap->read(data, bytesToRead, bytesRead);
}

int writeEcEntry(int slaveIndex, int entryIndex, uint64_t value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *entry = simulation->getEntry(slaveIndex, entryIndex);
    return entry ? entry->access->writeValue(value) : ERROR_MAIN_EC_ENTRY_NULL;
  }

  LOGINFO4("%s/%s:%d slave_index=%d entry=%d value=%" PRIu64 "\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveIndex,
           entryIndex,
           value);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  if (ec->getSlave(slaveIndex) == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  if (ec->getSlave(slaveIndex)->getEntry(entryIndex) ==
      NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return ec->getSlave(slaveIndex)->getEntry(entryIndex)->writeValueForce(value);
}

int writeEcEntryEcPath(char *ecPath,
                       uint64_t value) {
  LOGINFO4("%s/%s:%d ecPath=%s value=%" PRIu64 "\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ecPath,
           value);

  int  masterId   = -1;
  int  slaveIndex = -1;
  char alias[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  int  bitIndex = -1;

  int errorCode =
    parseEcPath(ecPath, &masterId, &slaveIndex, alias, &bitIndex);

  if (errorCode) {
    return errorCode;
  }

  if (auto *simulation = ecmcFindSimulation(masterId)) {
    auto *entry = simulation->findEntry(slaveIndex, alias);
    if (!entry) return ERROR_MAIN_EC_ENTRY_NULL;
    if (bitIndex >= entry->access->getBits() || bitIndex >= 64) return ERROR_MAIN_ECMC_LINK_INVALID;
    return bitIndex < 0 ? entry->access->writeValue(value) : entry->access->writeBit(bitIndex, value);
  }

  if (!ec->getInitDone() && (slaveIndex != -1)) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcSlave *slave = NULL;

  if (slaveIndex >= 0) {
    slave = ec->findSlave(slaveIndex);
  } else {    // simulation slave
    slave = ec->getSlave(slaveIndex);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string sEntryID = alias;

  ecmcEcEntry *entry = slave->findEntry(sEntryID);

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  if(bitIndex>=0) {
    return entry->writeBitForce(bitIndex, value);
  } 
  
  return entry->writeValueForce(value);  
}

int writeEcEntryEcPathTyped(char *ecPath,
                            char *value) {
  int  masterId   = -1;
  int  slaveIndex = -1;
  char alias[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
  int  bitIndex = -1;

  int errorCode =
    parseEcPath(ecPath, &masterId, &slaveIndex, alias, &bitIndex);

  if (errorCode) {
    return errorCode;
  }

  if (auto *simulation = ecmcFindSimulation(masterId)) {
    if (bitIndex >= 0) return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
    return simulation->setValue(slaveIndex, alias, value);
  }

  if (!ec->getInitDone() && (slaveIndex != -1)) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcSlave *slave = slaveIndex >= 0 ?
    ec->findSlave(slaveIndex) : ec->getSlave(slaveIndex);

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  ecmcEcEntry *entry = slave->findEntry(std::string(alias));

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  while (std::isspace(static_cast<unsigned char>(*value))) {
    value++;
  }

  errno = 0;
  char *end = NULL;

  if (bitIndex >= 0) {
    if (*value == '-') {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }

    uint64_t parsedValue = std::strtoull(value, &end, 0);
    while (end && std::isspace(static_cast<unsigned char>(*end))) {
      end++;
    }

    if ((errno == ERANGE) || (end == value) || !end || (*end != '\0')) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }

    return entry->writeBitForce(bitIndex, parsedValue);
  }

  if ((entry->getDataType() == ECMC_EC_F32) ||
      (entry->getDataType() == ECMC_EC_F64)) {
    double parsedValue = std::strtod(value, &end);

    while (end && std::isspace(static_cast<unsigned char>(*end))) {
      end++;
    }

    if ((errno == ERANGE) || (end == value) || !end || (*end != '\0') ||
        !std::isfinite(parsedValue)) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }

    return entry->writeDouble(parsedValue);
  }

  bool isSigned = (entry->getDataType() == ECMC_EC_S8) ||
                  (entry->getDataType() == ECMC_EC_S16) ||
                  (entry->getDataType() == ECMC_EC_S32) ||
                  (entry->getDataType() == ECMC_EC_S64);

  uint64_t parsedValue = 0;
  if (isSigned) {
    long long signedValue = std::strtoll(value, &end, 0);
    parsedValue = static_cast<uint64_t>(signedValue);
  } else {
    if (*value == '-') {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }
    parsedValue = std::strtoull(value, &end, 0);
  }

  while (end && std::isspace(static_cast<unsigned char>(*end))) {
    end++;
  }

  if ((errno == ERANGE) || (end == value) || !end || (*end != '\0')) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  return entry->writeValueForce(parsedValue);
}

int writeEcEntryIDString(int slavePosition, char *entryIDString,
                         uint64_t value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *entry = simulation->findEntry(slavePosition, entryIDString);
    return entry ? entry->access->writeValue(value) : ERROR_MAIN_EC_ENTRY_NULL;
  }

  LOGINFO4("%s/%s:%d slave_position=%d entry=%s value=%" PRIu64 "\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition,
           entryIDString,
           value);

  if (!ec->getInitDone() && (slavePosition != -1)) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcSlave *slave = NULL;

  if (slavePosition >= 0) {
    slave = ec->findSlave(slavePosition);
  } else {    // simulation slave
    slave = ec->getSlave(slavePosition);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string sEntryID = entryIDString;

  ecmcEcEntry *entry = slave->findEntry(sEntryID);

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return entry->writeValueForce(value);
}

int readEcEntry(int slaveIndex, int entryIndex, uint64_t *value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *entry = simulation->getEntry(slaveIndex, entryIndex);
    return entry ? entry->access->readValue(value) : ERROR_MAIN_EC_ENTRY_NULL;
  }

  LOGINFO4("%s/%s:%d slave_index=%d entry=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveIndex,
           entryIndex);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  if (ec->getSlave(slaveIndex) == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  if (ec->getSlave(slaveIndex)->getEntry(entryIndex) ==
      NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return ec->getSlave(slaveIndex)->getEntry(entryIndex)->readValue(value);
}

int readEcEntryIDString(int slavePosition, char *entryIDString,
                        uint64_t *value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *entry = simulation->findEntry(slavePosition, entryIDString);
    return entry ? entry->access->readValue(value) : ERROR_MAIN_EC_ENTRY_NULL;
  }

  LOGINFO4("%s/%s:%d slave_index=%d entry=%s\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition,
           entryIDString);

  if (!ec->getInitDone() && (slavePosition != -1)) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcSlave *slave = NULL;

  if (slavePosition >= 0) {
    slave = ec->findSlave(slavePosition);
  } else {    // simulation slave
    slave = ec->getSlave(slavePosition);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string tempEntryIDString = entryIDString;

  ecmcEcEntry *entry = slave->findEntry(tempEntryIDString);

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return entry->readValue(value);
}

int readEcEntryIndexIDString(int slavePosition, char *entryIDString,
                             int *value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!value) return ERROR_MAIN_ECMC_LINK_INVALID;
    *value = simulation->findEntryIndex(slavePosition, entryIDString);
    return *value < 0 ? ERROR_MAIN_EC_ENTRY_NULL : 0;
  }

  LOGINFO4("%s/%s:%d slave_index=%d entry=%s\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition,
           entryIDString);

  if (!ec->getInitDone() && (slavePosition != -1)) {
    return ERROR_MAIN_EC_NOT_INITIALIZED;
  }

  ecmcEcSlave *slave = NULL;

  if (slavePosition >= 0) {
    slave = ec->findSlave(slavePosition);
  } else {    // simulation slave
    slave = ec->getSlave(slavePosition);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string tempEntryIDString = entryIDString;

  int entryIndex = slave->findEntryIndex(tempEntryIDString);

  if (entryIndex < 0) return ERROR_MAIN_EC_ENTRY_NULL;

  *value = entryIndex;
  return 0;
}

int readEcSlaveIndex(int slavePosition, int *value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!value) return ERROR_MAIN_ECMC_LINK_INVALID;
    for (int i = 0; simulation->positionByIndex(i) != -2; ++i)
      if (simulation->positionByIndex(i) == slavePosition) { *value = i; return 0; }
    return ERROR_MAIN_EC_SLAVE_NULL;
  }

  LOGINFO4("%s/%s:%d slave_index=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slavePosition);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->findSlaveIndex(slavePosition, value);
}

int ecApplyConfig(int masterIndex) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->validate();
  }

  // Master index not used right now..
  LOGINFO4("%s/%s:%d value=%d\n", __FILE__, __FUNCTION__, __LINE__,
           masterIndex);

  int errorCode = 0;

  if ((errorCode = ec->compileRegInfo())) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: CompileRegInfo failed.\n",
                         __FILE__,
                         __FUNCTION__,
                         __LINE__);
    return errorCode;
  }
  return 0;
}

int ecSetDiagnostics(int value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "diagnostics", {value});
  }
  // Set diagnostics mode
  LOGINFO4("%s/%s:%d value=%d\n", __FILE__, __FUNCTION__, __LINE__, value);

  return ec->setDiagnostics(value);
}

int ecSetPortWiringCheckEnable(int enable) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "wiringCheck", {enable});
  }

  LOGINFO4("%s/%s:%d enable=%d\n", __FILE__, __FUNCTION__, __LINE__, enable);

  return ec->setPortWiringCheckEnable(enable != 0);
}

int ecSetSlavePortWiringCheckEnable(int slaveBusPosition, int enable) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(slaveBusPosition, "wiringCheck", {enable});
  }

  LOGINFO4("%s/%s:%d slave=%d enable=%d\n",
           __FILE__, __FUNCTION__, __LINE__, slaveBusPosition, enable);

  ecmcEcSlave *slave = ec->findSlave(slaveBusPosition);
  if (!slave) {
    return ERROR_MAIN_EC_SLAVE_NULL;
  }
  return slave->setPortWiringCheckEnable(enable);
}

int ecSetDomainFailedCyclesLimit(int value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "failedCyclesLimit", {value});
  }

  LOGINFO4("%s/%s:%d value=%d\n", __FILE__, __FUNCTION__, __LINE__, value);

  return ec->setDomainFailedCyclesLimitInterlock(value);
}

int ecEnablePrintouts(int value) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "printouts", {value});
  }

  LOGINFO4("%s/%s:%d value=%d\n", __FILE__, __FUNCTION__, __LINE__, value);

  WRITE_DIAG_BIT(FUNCTION_ETHERCAT_DIAGNOSTICS_BIT, value);

  return 0;
}

int ecSetDelayECOkAtStartup(int milliseconds) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "startupDelay", {milliseconds});
  }

  LOGINFO4("%s/%s:%d milliseconds=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           milliseconds);
  return ec->setEcOkDelayCycles((int)(milliseconds / ((mcuPeriod / 1E6))));
}

int ecPrintAllHardware() {
  if (auto *simulation = ecmcSelectedSimulation()) {
    for (int i = 0; simulation->positionByIndex(i) != -2; ++i) {
      int position = simulation->positionByIndex(i);
      auto *device = simulation->findDevice(position);
      printf("SIMULATION ec%d.s%d vendor=0x%x product=0x%x entries=%zu\n",
        simulation->id(), position, device->vendor, device->product, device->entries.size());
    }
    return 0;
  }

  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  return ec->printAllConfig();
}

int ecPrintSlaveConfig(int slaveIndex) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *device = simulation->findDevice(simulation->positionByIndex(slaveIndex));
    if (!device) return ERROR_MAIN_EC_SLAVE_NULL;
    printf("SIMULATION ec%d slave-index=%d entries=%zu objects=%zu settings=%zu\n",
      simulation->id(), slaveIndex, device->entries.size(), device->objects.size(), device->settings.size());
    return 0;
  }

  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  return ec->printSlaveConfig(slaveIndex);
}

int ecPrintControlTiming(int inputSlaveBusPosition,
                         int outputSlaveBusPosition) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }

  ecmcEcSlave *inputSlave = ec->findSlave(inputSlaveBusPosition);
  ecmcEcSlave *outputSlave = ec->findSlave(outputSlaveBusPosition);
  if (!inputSlave || !outputSlave) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  const ecmcEcDcConfig& inputDc = inputSlave->getDcConfig();
  const ecmcEcDcConfig& outputDc = outputSlave->getDcConfig();
  const ecmcEcTimingPath path = ecmcEcCalculateTimingPathNs(
    ec->getCycleTiming(), inputSlave->getInputTiming(), inputDc,
    inputSlave->getDcSchedule(), outputSlave->getOutputTiming(), outputDc,
    outputSlave->getDcSchedule());
  if (!path.valid) {
    printf("# Control timing input slave %d -> output slave %d: unresolved "
           "(status=%u; run EcPrintSlaveConfig for endpoint fields)\n",
           inputSlaveBusPosition, outputSlaveBusPosition,
           static_cast<unsigned int>(path.status));
    return 0;
  }
  printf("# Control timing input slave %d -> output slave %d: "
         "source=%u delayNs=%lld uncertaintyNs=%llu\n",
         inputSlaveBusPosition, outputSlaveBusPosition,
         static_cast<unsigned int>(path.source),
         static_cast<long long>(path.delayNs),
         static_cast<unsigned long long>(path.uncertaintyNs));
  return 0;
}

int linkEcEntryToEcStatusOutput(int slaveIndex, char *entryIDString) {
  LOGINFO4("%s/%s:%d slave_index=%d entry=%s\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           slaveIndex,
           entryIDString);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  ecmcEcSlave *slave = NULL;

  if (slaveIndex >= 0) {
    slave = ec->findSlave(slaveIndex);
  } else {
    slave = ec->getSlave(slaveIndex);
  }

  if (slave == NULL) return ERROR_MAIN_EC_SLAVE_NULL;

  std::string sEntryID = entryIDString;

  ecmcEcEntry *entry = slave->findEntry(sEntryID);

  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;


  if (entry == NULL) return ERROR_MAIN_EC_ENTRY_NULL;

  return ec->setEcStatusOutputEntry(entry);
}

int ecVerifySlave(uint16_t alias,  /**< Slave alias. */
                  uint16_t slavePos,   /**< Slave position. */
                  uint32_t vendorId,   /**< Expected vendor ID. */
                  uint32_t productCode,  /**< Expected product code. */
                  uint32_t revisionNum /**< Revision number*/) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    int error = simulation->addDevice(alias, slavePos, vendorId, productCode);
    if (!error && revisionNum) error = simulation->setObject(slavePos, 0x1018, 3, &revisionNum, sizeof(revisionNum));
    return error;
  }

  ecmcEcSlaveVerifyProduct product;
  product.productCode          = productCode;
  product.revisionNum          = revisionNum;
  product.revisionCheckEnabled = revisionNum > 0;

  return ecVerifySlaveProducts(alias, slavePos, vendorId, &product, 1);
}

int ecVerifySlaveProducts(uint16_t alias,  /**< Slave alias. */
                          uint16_t slavePos,   /**< Slave position. */
                          uint32_t vendorId,   /**< Expected vendor ID. */
                          const ecmcEcSlaveVerifyProduct *products,
                          int productCount) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!products || productCount <= 0) return ERROR_MAIN_ECMC_LINK_INVALID;
    auto *device = simulation->findDevice(slavePos);
    if (!device) return simulation->addDevice(alias, slavePos, vendorId, products[0].productCode);
    if (device->vendor != vendorId || device->alias != alias) return ERROR_MAIN_ECMC_LINK_INVALID;
    for (int i = 0; i < productCount; ++i) if (device->product == products[i].productCode) return 0;
    return ERROR_MAIN_ECMC_LINK_INVALID;
  }

  LOGINFO4(
    "%s/%s:%d alias=%d slavePos=%d, vendorId=0x%x, productCount=%d\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    alias,
    slavePos,
    vendorId,
    productCount);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  int allowOffline = 0;

  int errorCode = ec->getDomAllowOffline(&allowOffline);

  if (errorCode) {
    return errorCode;
  }

  errorCode = ec->verifySlave(alias,
                              slavePos,
                              vendorId,
                              products,
                              productCount);

  if (allowOffline && errorCode) {
    ecmcRtLoggerLogWarning("%s/%s:%d: WARNING: Slave offline. Domain allowed to be offline.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    return 0;  // allowed to be offline
  }

  return errorCode;
}

int ecGetSlaveVendorId(uint16_t  alias, /**< Slave alias. */
                       uint16_t  slavePos,       /**< Slave position. */
                       uint32_t *result) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *device = simulation->findDevice(slavePos);
    if (!device || !result) return ERROR_MAIN_EC_SLAVE_NULL;
    *result = device->vendor; return 0;
  }

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  *result = ec->getSlaveVendorId(alias, slavePos);
  return 0;
}

int ecGetSlaveProductCode(uint16_t  alias, /**< Slave alias. */
                          uint16_t  slavePos,       /**< Slave position. */
                          uint32_t *result) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    auto *device = simulation->findDevice(slavePos);
    if (!device || !result) return ERROR_MAIN_EC_SLAVE_NULL;
    *result = device->product; return 0;
  }

  if (!ec->getInitDone()) return 0;

  *result = ec->getSlaveProductCode(alias, slavePos);
  return 0;
}

int ecGetSlaveRevisionNum(uint16_t  alias, /**< Slave alias. */
                          uint16_t  slavePos,       /**< Slave position. */
                          uint32_t *result) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!result || !simulation->findDevice(slavePos)) return ERROR_MAIN_EC_SLAVE_NULL;
    *result = 0;
    simulation->getObject(slavePos, 0x1018, 3, result, sizeof(*result));
    return 0;
  }

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  *result = ec->getSlaveRevisionNum(alias, slavePos);
  return 0;
}

int ecGetSlaveSerialNum(uint16_t  alias, /**< Slave alias. */
                        uint16_t  slavePos,       /**< Slave position. */
                        uint32_t *result) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!result || !simulation->findDevice(slavePos)) return ERROR_MAIN_EC_SLAVE_NULL;
    *result = 0;
    simulation->getObject(slavePos, 0x1018, 4, result, sizeof(*result));
    return 0;
  }

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  *result = ec->getSlaveSerialNum(alias, slavePos);
  return 0;
}

int ecGetSlaveSdoReadSupport(uint16_t alias,
                             uint16_t slavePos,
                             uint32_t *result) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    if (!result || !simulation->findDevice(slavePos))
      return ERROR_MAIN_EC_SLAVE_NULL;
    *result = 1; // Simulation provides memory-backed SDO access.
    return 0;
  }
  if (!result) return ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED;
  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;
  return ec->getSlaveSdoReadSupport(alias, slavePos, result);
}

int ecUseClockRealtime(int useClkRT) {
  if (auto *simulation = ecmcSelectedSimulation()) {
    return simulation->setSetting(-1, "clockRealtime", {useClkRT});
  }

  LOGINFO4("%s/%s:%d useClkRT=%d \n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           useClkRT);

  if (!ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;

  return ec->useClockRealtime(useClkRT);
}

int ecAddStartupSdoU32SumCheck(int slave, int index1, int sub1, int index2, int sub2,
                               int maxEach, int maxSum) {
  if (ecmcSelectedSimulation()) {
    return 0;
  }
  if (!ec || !ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;
  return ec->addStartupSdoU32SumCheck(slave, index1, sub1, index2, sub2, maxEach, maxSum);
}

int ecConfigureSdoQueue(int slavePosition, const char *name,
                        int writeOnValue, int preopOnly) {
  if (ecmcSelectedSimulation()) {
    return ERROR_MAIN_IO_CONFIG_UNSUPPORTED;
  }
  if (!ec || !ec->getInitDone()) return ERROR_MAIN_EC_NOT_INITIALIZED;
  return ec->configureSdoQueue(slavePosition,name,writeOnValue,preopOnly);
}

int ecSetSdoStartupFailureFatal(int enable) {
  if (enable != 0 && enable != 1) return ERROR_MAIN_PARSER_INVALID_FORMAT;
  ec->setSdoStartupFailureFatal(enable != 0);
  return 0;
}
