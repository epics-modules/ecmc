/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcEc.h
*
*  Created on: Dec 1, 2015
*      Author: anderssandstrom
*
\*************************************************************************/

#ifndef ECMCEC_H_
#define ECMCEC_H_

#include <atomic>
#include <string>
#include "stdio.h"
#include "ecrt.h"
#include "ecmcDefinitions.h"
#include "ecmcError.h"
#include "ecmcOctetIF.h"  // Logging macros
#include "ecmcAsynPortDriver.h"
#include "ecmcEcEntry.h"
#include "ecmcEcSDO.h"
#include "ecmcEcSlave.h"
#include "ecmcEcMemMap.h"
#include "ecmcEcTiming.h"
#include <vector>

// EC ERRORS
#define ERROR_EC_MAIN_REQUEST_FAILED 0x26000
#define ERROR_EC_MAIN_CREATE_DOMAIN_FAILED 0x26001
#define ERROR_EC_MAIN_INVALID_SLAVE_INDEX 0x26002
#define ERROR_EC_MAIN_MASTER_ACTIVATE_FAILED 0x26003
#define ERROR_EC_MAIN_SLAVE_NULL 0x26004
#define ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED 0x26005
#define ERROR_EC_MAIN_GET_ENTRY_INFO_FAILED 0x26007
#define ERROR_EC_MAIN_DOM_REG_PDO_ENTRY_LIST_FAILED 0x26008
#define ERROR_EC_MAIN_SDO_ARRAY_FULL 0x26009
#define ERROR_EC_MAIN_SDO_ENTRY_NULL 0x2600A
#define ERROR_EC_MAIN_SDO_READ_FAILED 0x2600B
#define ERROR_EC_MAIN_SLAVE_ARRAY_FULL 0x2600D
#define ERROR_EC_AL_STATE_INIT 0x2600E
#define ERROR_EC_AL_STATE_PREOP 0x2600F
#define ERROR_EC_AL_STATE_SAFEOP 0x26010
#define ERROR_EC_LINK_DOWN 0x26011
#define ERROR_EC_RESPOND_VS_CONFIG_SLAVES_MISSMATCH 0x26012
#define ERROR_EC_STATUS_NOT_OK 0x26013
#define ERROR_EC_ALIAS_TO_LONG 0x26014
#define ERROR_EC_ASYN_PORT_OBJ_NULL 0x26015
#define ERROR_EC_ASYN_PORT_CREATE_PARAM_FAIL 0x26016
#define ERROR_EC_ASYN_SKIP_CYCLES_INVALID 0x26017
#define ERROR_EC_MEM_MAP_INDEX_OUT_OF_RANGE 0x26018
#define ERROR_EC_MEM_MAP_START_ENTRY_NULL 0x26019
#define ERROR_EC_MEM_MAP_NULL 0x2601A
#define ERROR_EC_ASYN_ALIAS_NOT_VALID 0x2601B
#define ERROR_EC_AUTO_CONFIG_BUFFER_OVERFLOW 0x2601C
#define ERROR_EC_AUTO_CONFIG_MASTER_INFO_FAIL 0x2601D
#define ERROR_EC_AUTO_CONFIG_SLAVE_INFO_FAIL 0x2601E
#define ERROR_EC_AUTO_CONFIG_SM_INFO_FAIL 0x2601F
#define ERROR_EC_AUTO_CONFIG_PDO_INFO_FAIL 0x2601F
#define ERROR_EC_AUTO_CONFIG_ENTRY_INFO_FAIL 0x26020
#define ERROR_EC_AUTO_CONFIG_MASTER_NOT_SELECTED_FAIL 0x26021
#define ERROR_EC_AUTO_CONFIG_SLAVE_INDEX_OUT_OF_RANGE 0x26022
#define ERROR_EC_AUTO_CONFIG_DIRECTION_INVALID 0x26023
#define ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW 0x26024
#define ERROR_EC_MASTER_NULL 0x26025
#define ERROR_EC_SLAVE_VERIFICATION_FAIL 0x26026
#define ERROR_EC_NO_VALID_CONFIG 0x26027
#define ERROR_EC_DATATYPE_NOT_VALID 0x26028
#define ERROR_EC_CYCLIC_ENTRY_DATATYPE_MISMATCH 0x26029
#define ERROR_EC_CYCLIC_ENTRY_DESTINATION_NOT_OUTPUT 0x2602A

class ecmcEc : public ecmcError {
public:
  ecmcEc(ecmcAsynPortDriver *asynPortDriver);
  ~ecmcEc();
  int init(int nMasterIndex);
  int addDomain(int exeCycles,
                int offsetCycles);
  int addSlave(
    uint16_t alias,   /**< Slave alias. */
    uint16_t position,   /**< Slave position. */
    uint32_t vendorId,   /**< Expected vendor ID. */
    uint32_t productCode /**< Expected product code. */);
  ecmcEcSlave* getSlave(int slave);  // NOTE: index not bus position
  ec_master_t* getMaster();
  int          getMasterIndex();
  bool         getInitDone();
  void         receive(timespec receiveTime,
                       timespec timeOffset);
  void         send(timespec timeOffset);
  void         setTimeOffest(timespec timeOffset);  // only valid if clock monotonic
  int          compileRegInfo();
  void         checkDomainsState();
  int          checkSlaveConfState(int slave);
  bool         checkSlavesConfState();
  bool         checkState();
  int          activate();
  int          setDiagnostics(bool diag);
  int          addSDOWrite(uint16_t slavePosition,
                           uint16_t sdoIndex,
                           uint8_t  sdoSubIndex,
                           uint32_t value,
                           int      byteSize);
  int addSDOWriteDT(uint16_t       slavePosition,
                    uint16_t       sdoIndex,
                    uint8_t        sdoSubIndex,
                    const char    *value,
                    ecmcEcDataType dt);
  int writeAndVerifySDOs();
  int readSDO(uint16_t  slavePosition,
              uint16_t  sdoIndex,
              uint8_t   sdoSubIndex,
              int       byteSize,
              uint32_t *value);

  int writeSDO(uint16_t slavePosition,
               uint16_t sdoIndex,
               uint8_t  sdoSubIndex,
               uint32_t value,
               int      byteSize);
  int addSDOWriteComplete(uint16_t    slavePosition,
                          uint16_t    sdoIndex,
                          const char *valueString,
                          int         byteSize);
  int addSDOWriteBuffer(uint16_t    slavePosition,
                        uint16_t    sdoIndex,
                        uint8_t     sdoSubIndex,
                        const char *dataBuffer,
                        int         byteSize);
  int addSDOAsync(uint16_t       slaveBusPosition,
                  uint16_t       index,
                  uint8_t        subIndex,
                  ecmcEcDataType dt,
                  std::string    idString,
                  size_t         arrayBytes = 0);
  int configureSdoQueue(int slave, const char *name, int writeOnValue, int preopOnly);
  bool hasQueuedSdos() const { return !queuedSdos_.empty(); }
  int startupSdoError() const;
  bool startupSdosReady() const { return !sdoQueue_.startupHeld(); }
  void setSdoStartupFailureFatal(bool enable) { sdoStartupFailureFatal_ = enable; }
  void reportStartupSdoStatus() const;
  int validateStartupSdo(const ecmcEcAsyncSDO *sdo);
  int addStartupSdoU32SumCheck(int slave, int index1, int sub1, int index2, int sub2,
                              int maxEach, int maxSum);
  ecmcSdoQueue &sdoQueue() { return sdoQueue_; }
  int readSoE(uint16_t slavePosition,  /**< Slave position. */
              uint8_t  driveNo,  /**< Drive number. */
              uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
              size_t   byteSize,  /**< Size of data to read. */
              uint8_t *value  /**< Pointer to data to read. */
              );
  int writeSoE(uint16_t slavePosition,  /**< Slave position. */
               uint8_t  driveNo,  /**< Drive number. */
               uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
               size_t   byteSize,  /**< Size of data to write. */
               uint8_t *value  /**< Pointer to data to write. */
               );
  int addEntry(
    uint16_t       position,                // Slave position.
    uint32_t       vendorId,                // Expected vendor ID.
    uint32_t       productCode,             // Expected product code.
    ec_direction_t direction,
    uint8_t        syncMangerIndex,
    uint16_t       pdoIndex,
    uint16_t       entryIndex,
    uint8_t        entrySubIndex,
    ecmcEcDataType dt,
    std::string    id,
    int            useInRealTime,
    bool           useExistingMapping = false,
    bool           registerByPosition = false,
    unsigned int   entryPosition = 0);
  int addEntryAlias(uint16_t    position,
                    std::string entryId,
                    std::string alias);
  int addCyclicEntryWrite(ecmcEcEntry *toEntry,
                          ecmcEcEntry *fromEntry,
                          bool force);
  int reportCyclicEntryWrites();
  int getCyclicEntryWriteFlags(const void *data, int *copyBits) const;
  int addSimEntry(int       position,     // Slave position.
                  std::string    id,
                  ecmcEcDataType dt,
                  uint64_t value);
  int addMemMap(uint16_t       startEntryBusPosition,
                std::string    startEntryIDString,
                int            byteSize,
                ec_direction_t direction,
                ecmcEcDataType dt,
                std::string    memMapIDString);
  int addDataItem(uint16_t       startEntryBusPosition,
                  std::string    startEntryIDString,
                  int            entryByteOffset,
                  int            entryBitOffset,
                  ec_direction_t direction,
                  ecmcEcDataType dt,
                  std::string    id);
  ecmcEcMemMap* findMemMap(std::string name);
  int           findMemMapId(std::string name);
  ecmcEcMemMap* getMemMap(int index);
  ecmcEcSlave*  findSlave(int busPosition);

  int           findSlaveIndex(int  busPosition,
                               int *slaveIndex);
  int           statusOK();
  void          warnEcPortWiring();
  int           setPortWiringCheckEnable(bool enable);
  int           setDomainFailedCyclesLimitInterlock(int cycles);
  void          slowExecute();
  int           reset();
  int           setEcStatusOutputEntry(ecmcEcEntry *entry);
  int           initAsyn(ecmcAsynPortDriver *asynPortDriver);
  int           printAllConfig();
  int           printSlaveConfig(int slaveIndex);
  int           validate();
  int           verifySlave(uint16_t alias,  /**< Slave alias. */
                            uint16_t slavePos,   /**< Slave position. */
                            uint32_t vendorId,   /**< Expected vendor ID. */
                            uint32_t productCode,  /**< Expected product code. */
                            uint32_t revisionNum /**< Revision number*/);
  int           verifySlave(uint16_t alias,  /**< Slave alias. */
                            uint16_t slavePos,   /**< Slave position. */
                            uint32_t vendorId,   /**< Expected vendor ID. */
                            const ecmcEcSlaveVerifyProduct *products,
                            int productCount);

  int      checkReadyForRuntime();
  uint64_t getTimeNs();
  uint64_t getTimeNs(int clock);  // Get time from a sepcific clock (CLOCK_REALTIME, CLOCK_MONOMTONIC)
  uint64_t getTimeOffsetNs(); // Get time offset if monotonic
  uint64_t getLastReceiveTimeNs();
  uint64_t getLastSendTimeNs();
  const ecmcEcCycleTiming& getCycleTiming() const;
  bool timingStartupReady() const;
  void reportStartupBlockers(bool realtime = false) const;
  void resetStartupCommunicationErrors();
  uint32_t getSlaveVendorId(uint16_t alias,       /**< Slave alias. */
                            uint16_t slavePos /**< Slave position. */);
  uint32_t getSlaveProductCode(uint16_t alias,       /**< Slave alias. */
                               uint16_t slavePos /**< Slave position. */);
  uint32_t getSlaveRevisionNum(uint16_t alias,       /**< Slave alias. */
                               uint16_t slavePos /**< Slave position. */);
  uint32_t getSlaveSerialNum(uint16_t alias,       /**< Slave alias. */
                             uint16_t slavePos /**< Slave position. */);
  int      getSlaveSdoReadSupport(uint16_t alias,  /**< Slave alias. */
                                  uint16_t slavePos, /**< Slave position. */
                                  uint32_t *result);
  int      useClockRealtime(bool useClkRT);
  bool     getScanBusyNotRT();

  // Some slaves report OP but still not returning valid data for some seconds then use this command.
  int      setEcOkDelayCycles(int cycles);
  int      setDomAllowOffline(int allow);
  int      setEcAllowOffline(int allow);
  int      getDomState(int domId);
  int      getDomAllowOffline(int *allow);
  int      getEcAllowOffline();

private:
  struct cyclicEntryWrite {
    ecmcEcEntry *toEntry;
    ecmcEcEntry *fromEntry;
    uint64_t mask;
    int copyBits;
    bool force;
  };

  void     initVars();
  int      updateInputProcessImage();
  void     updateTimingDiscoveryGate(uint64_t receiveTimeNs);
  int      updateOutProcessImage();
  void     updateCyclicEntryWrites();
  timespec timespecAdd(timespec time1,
                       timespec time2);
  bool     validEntryType(ecmcEcDataType dt);
  ec_master_t *master_;
  struct StartupSdoU32SumCheck {
    int slave;
    uint16_t indices[2];
    uint8_t subindices[2];
    uint32_t maxEach;
    uint32_t maxSum;
  };
  std::vector<StartupSdoU32SumCheck> startupSdoU32SumChecks_;
  int validateStartupSdoU32Sums();
  ecmcSdoQueue sdoQueue_{ERROR_EC_SDO_QUEUE_FULL};
  std::vector<ecmcEcAsyncSDO *> queuedSdos_;
  ec_master_state_t masterStateOld_;
  ec_master_state_t masterState_;
  int slaveCounter_;
  int entryCounter_;
  ecmcEcSlave *slaveArray_[EC_MAX_SLAVES];
  // Non-owning, direct lookup populated by addSlave() during configuration.
  // Keeping it with the master avoids stale per-encoder binding caches.
  std::vector<ecmcEcSlave *> slavesByBusPosition_;
  ec_pdo_entry_reg_t slaveEntriesReg_[EC_MAX_ENTRIES];
  unsigned int pdoByteOffsetArray_[EC_MAX_ENTRIES];
  unsigned int pdoBitOffsetArray_[EC_MAX_ENTRIES];
  bool initDone_;
  bool diag_;
  bool useClockRealtime_;
  ecmcEcSlave *simSlave_;
  int slavesOK_;
  int masterOK_;
  int domainsOK_;
  bool inStartupPhase_;
  bool portWiringCheckEnabled_;
  bool sdoStartupFailureFatal_;

  ecmcEcMemMap *ecMemMapArray_[EC_MAX_MEM_MAPS];
  ecmcEcMemMap *ecMemMapRtInput_[EC_MAX_MEM_MAPS];
  ecmcEcMemMap *ecMemMapRtOutput_[EC_MAX_MEM_MAPS];
  int ecMemMapArrayCounter_;
  int ecMemMapRtInputCounter_;
  int ecMemMapRtOutputCounter_;
  size_t domainSize_;
  ecmcEcEntry *statusOutputEntry_;
  int masterIndex_;
  int masterAlStates_;
  int masterLinkUp_;
  uint32_t statusWordMaster_;
  uint32_t statusWordDomain_;
  int ecStatOk_;
  int domainFailCyclesLimit_;

  std::vector<ecmcEcDomain *>domains_;
  std::vector<cyclicEntryWrite> cyclicEntryWrites_;
  int domainCounter_;
  ecmcAsynPortDriver *asynPortDriver_;
  ecmcAsynDataItem *ecAsynParams_[ECMC_ASYN_EC_PAR_COUNT];
  timespec timeOffset_;
  epicsTimeStamp epicsTime_;
  struct timespec timeRel_;
  struct timespec timeAbs_;
  uint64_t lastReceiveTimeNs_;
  uint64_t lastSendTimeNs_;
  ecmcEcCycleTiming cycleTiming_;
  std::atomic<bool> timingReadsReleased_{false};
  uint64_t timingStableSinceNs_ = 0;
  uint64_t timingLastHealthyRxNs_ = 0;
  uint64_t timingNextOpCheckNs_ = 0;
  bool timingAllRequiredOp_ = false;
  std::vector<int> timingRequiredDomains_;
  int delayEcOKCycles_;
  int startupCounter_;
  ecmcEcDomain *currentDomain_;
  int allowOffline_;
};
#endif  /* ECMCEC_H_ */
