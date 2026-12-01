/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcEc.cpp
*
*  Created on: Dec 1, 2015
*      Author: anderssandstrom
*
\*************************************************************************/

#include "ecmcEc.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <time.h>
#include <string>
#include "ecmcErrorsList.h"
#include "ecmcMainThread.h"
#include "ecmcRtLogger.h"

#define ecmcRtLoggerLogWarning(...) \
  ECMC_RT_LOG_WARNING_SOURCE(ECMC_RT_LOG_SOURCE_ETHERCAT, -1, __VA_ARGS__)

extern app_mode_type appModeStat;
extern double mcuFrequency;
extern double mcuPeriod;

static int validateLocalEcEntryAliasId(const std::string& id) {
  if ((id.rfind(ECMC_EC_STR, 0) == 0) && (id.find(".s") != std::string::npos)) {
    return ERROR_EC_ASYN_ALIAS_NOT_VALID;
  }
  return 0;
}

ecmcEc::ecmcEc(ecmcAsynPortDriver *asynPortDriver) {
  initVars();
  setErrorID(ERROR_EC_STATUS_NOT_OK);
  asynPortDriver_ = asynPortDriver;
  simSlave_       =
    new ecmcEcSlave(asynPortDriver_, 0, NULL, NULL, 0, -1, 0, 0);
  if (simSlave_) {
    int errorCode = simSlave_->getErrorID();
    if (errorCode) {
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Simulation slave creation failed: %s (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             ecmcError::convertErrorIdToString(errorCode),
             errorCode);
      delete simSlave_;
      simSlave_ = NULL;
      setErrorID(errorCode);
    }
  }
}

void ecmcEc::initVars() {
  errorReset();
  slaveCounter_          = 0;
  initDone_              = false;
  diag_                  = true;
  useClockRealtime_      = false;
  simSlave_              = NULL;
  master_                = NULL;
  currentDomain_         = NULL;
  slavesOK_              = 0;
  masterOK_              = 0;
  domainsOK_             = 0;
  domainFailCyclesLimit_ = 0;
  masterAlStates_        = 0;
  masterLinkUp_          = 0;
  statusWordMaster_      = 0;
  ecStatOk_              = 0;
  delayEcOKCycles_       = -1;
  startupCounter_        = 0;
  domainCounter_         = 0;
  allowOffline_          = 0;
  portWiringCheckEnabled_ = true;
  sdoStartupFailureFatal_ = false;
  epicsTimeGetCurrent(&epicsTime_);
  clock_gettime(CLOCK_REALTIME, &timeRel_);
  clock_gettime(CLOCK_REALTIME, &timeAbs_);
  lastReceiveTimeNs_ = 0;
  lastSendTimeNs_    = 0;
  for (int i = 0; i < EC_MAX_SLAVES; i++) {
    slaveArray_[i] = NULL;
  }

  for (int i = 0; i < EC_MAX_ENTRIES; i++) {
    pdoByteOffsetArray_[i]           = 0;
    pdoBitOffsetArray_[i]            = 0;
    slaveEntriesReg_[i].alias        = 0;
    slaveEntriesReg_[i].bit_position = 0;
    slaveEntriesReg_[i].index        = 0;
    slaveEntriesReg_[i].offset       = 0;
    slaveEntriesReg_[i].position     = 0;
    slaveEntriesReg_[i].product_code = 0;
    slaveEntriesReg_[i].subindex     = 0;
    slaveEntriesReg_[i].vendor_id    = 0;
  }

  memset(&masterState_,    0, sizeof(masterState_));
  memset(&masterStateOld_, 0, sizeof(masterStateOld_));

  inStartupPhase_ = true;
  asynPortDriver_ = NULL;

  ecMemMapArrayCounter_ = 0;
  ecMemMapRtInputCounter_  = 0;
  ecMemMapRtOutputCounter_ = 0;

  for (int i = 0; i < EC_MAX_MEM_MAPS; i++) {
    ecMemMapArray_[i]      = NULL;
    ecMemMapRtInput_[i]    = NULL;
    ecMemMapRtOutput_[i]   = NULL;
  }
  domainSize_        = 0;
  statusOutputEntry_ = NULL;
  masterIndex_       = -1;
  entryCounter_      = 0;

  for (int i = 0; i < ECMC_ASYN_EC_PAR_COUNT; i++) {
    ecAsynParams_[i] = NULL;
  }
  memset(&timeOffset_, 0, sizeof(timeOffset_));
}

int ecmcEc::init(int nMasterIndex) {
  if (nMasterIndex < 0) { // Start without ethercat
    masterIndex_ = nMasterIndex;
    return 0;
  }

  master_ = ecrt_request_master(nMasterIndex);

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: EtherCAT master request failed (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_REQUEST_FAILED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_REQUEST_FAILED);
  }

  // If this fucntion is called several times then the domains needs to be readded
  if (initDone_) {
    ecmcRtLoggerLogWarning("%s/%s:%d: WARNING: EtherCAT master already initialized once.\n",
           __FILE__,
           __FUNCTION__,
           __LINE__);
    domains_.clear();
  }

  initDone_    = true;
  masterIndex_ = nMasterIndex;

  // Create default domain at ec-rate
  int errorCode = addDomain(0, 0);
  if (errorCode) {
    return errorCode;
  }

  return initAsyn(asynPortDriver_);
}

ecmcEc::~ecmcEc() {
  ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                             "%s/%s:%d: DEBUG: Deleting Ec.\n",
                             __FILE__,
                             __FUNCTION__,
                             __LINE__);

  for (int i = 0; i < slaveCounter_; i++) {
    delete slaveArray_[i];
    slaveArray_[i] = NULL;
  }

  if (simSlave_ != NULL) {
    delete simSlave_;
    simSlave_ = NULL;
  }

  for (int i = 0; i < EC_MAX_MEM_MAPS; i++) {
    delete ecMemMapArray_[i];
    ecMemMapArray_[i] = NULL;
  }

  for (int i = 0; i < ECMC_ASYN_EC_PAR_COUNT; i++) {
    delete ecAsynParams_[i];
    ecAsynParams_[i] = NULL;
  }

  if (master_) {
    ecrt_release_master(master_);
  }
}

bool ecmcEc::getInitDone() {
  return initDone_;
}

ec_master_t * ecmcEc::getMaster() {
  return master_;
}

int ecmcEc::getMasterIndex() {
  return masterIndex_;
}

int ecmcEc::addSlave(
  uint16_t alias,  /**< Slave alias. */
  uint16_t position,  /**< Slave position. */
  uint32_t vendorId,  /**< Expected vendor ID. */
  uint32_t productCode /**< Expected product code. */) {
  ECMC_RT_LOG_ETHERCAT_DEBUG(
    -1,
    "%s/%s:%d: DEBUG: Adding EtherCAT slave (alias=%d, position=%d, vendorId=%x, productCode=%x).\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    alias,
    position,
    vendorId,
    productCode);

  if (slaveCounter_ < EC_MAX_SLAVES - 1) {
    if (slavesByBusPosition_.size() <= position) {
      slavesByBusPosition_.resize(static_cast<size_t>(position) + 1, nullptr);
    }
    slaveArray_[slaveCounter_] = new ecmcEcSlave(asynPortDriver_,
                                                 masterIndex_,
                                                 master_,
                                                 currentDomain_,
                                                 alias,
                                                 position,
                                                 vendorId,
                                                 productCode);
    int errorCode = slaveArray_[slaveCounter_]->getErrorID();
    if (errorCode) {
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave %d (0x%x,0x%x): Creation failed: %s (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             position,
             vendorId,
             productCode,
             ecmcError::convertErrorIdToString(errorCode),
             errorCode);
      delete slaveArray_[slaveCounter_];
      slaveArray_[slaveCounter_] = NULL;
      return -errorCode;
    }
    // Preserve findSlave's original first-match behavior for duplicate positions.
    if (!slavesByBusPosition_[position]) {
      slavesByBusPosition_[position] = slaveArray_[slaveCounter_];
    }
    slaveCounter_++;

    ecAsynParams_[ECMC_ASYN_EC_PAR_SLAVE_COUNT_ID]->refreshParam(1);
    asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                        ECMC_ASYN_DEFAULT_ADDR);

    return slaveCounter_ - 1;
  } else {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave Array full (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_ARRAY_FULL);
    return -setErrorID(__FILE__,
                       __FUNCTION__,
                       __LINE__,
                       ERROR_EC_MAIN_SLAVE_ARRAY_FULL);
  }
}

ecmcEcSlave * ecmcEc::getSlave(int slaveIndex) {
  if ((slaveIndex >= EC_MAX_SLAVES) || (slaveIndex < -1) ||
      (slaveIndex >= slaveCounter_)) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Invalid slave index (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    setErrorID(__FILE__,
               __FUNCTION__,
               __LINE__,
               ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return NULL;
  }

  if (slaveIndex == -1) {
    return simSlave_;
  }

  if (slaveArray_[slaveIndex] == NULL) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_MAIN_SLAVE_NULL);
    return NULL;
  }

  return slaveArray_[slaveIndex];
}

// Startup-only diagnostics using the master's completed scan. Never issue
// register writes, modify DC setup, or turn a wiring warning into an interlock.
static void warnEcPortWiring(ec_master_t *master,
                             int masterIndex,
                             ecmcEc *ec) {
  if (!master) {
    return;
  }

  printf("INFO: Checking EtherCAT port wiring on master %d.\n", masterIndex);

  ec_master_info_t masterInfo = {};
  if (ecrt_master(master, &masterInfo) || masterInfo.scan_busy) {
    ecmcLogBufferLogWarning(
      "ec%d: EtherCAT wiring check unavailable (master information unavailable "
      "or bus scan in progress).", masterIndex);
    printf("WARNING: ec%d: EtherCAT wiring check unavailable (master information "
           "unavailable or bus scan in progress).\n", masterIndex);
    ecmcRtLoggerLogWarning(
      "WARNING: ec%d: EtherCAT wiring check unavailable (master information "
      "unavailable or bus scan in progress).\n", masterIndex);
    return;
  }

  for (unsigned int position = 0; position < masterInfo.slave_count; ++position) {
    ec_slave_info_t info = {};
    if (ecrt_master_get_slave(master, position, &info)) {
      ecmcLogBufferLogWarning(
        "ec%d.s%u: EtherCAT wiring check unavailable (slave information read failed).",
        masterIndex, position);
      printf("WARNING: ec%d.s%u: EtherCAT wiring check unavailable "
             "(slave information read failed).\n", masterIndex, position);
      ecmcRtLoggerLogWarning(
        "WARNING: ec%d.s%u: EtherCAT wiring check unavailable "
        "(slave information read failed).\n", masterIndex, position);
      continue;
    }

    ecmcEcSlave *slave = ec ? ec->findSlave(position) : NULL;
    if (!slave || !slave->getPortWiringCheckEnable()) {
      continue;
    }

    printf("INFO: Checking EtherCAT port wiring for ec%d.s%u (%.*s).\n",
           masterIndex,
           position,
           EC_MAX_STRING_LENGTH,
           info.name);

    // External Ethernet input only: do not diagnose internal E-bus terminals
    // or assume that an unimplemented/unconfigured port is an unplugged IN.
    if (info.error_flag || info.ports[0].desc != EC_PORT_MII) {
      continue;
    }

    for (unsigned int port = 1; port < EC_MAX_PORTS; ++port) {
      const auto &input = info.ports[0];
      const auto &other = info.ports[port];
      if (other.desc != EC_PORT_MII || !other.link.link_up ||
          other.link.loop_closed) {
        continue;
      }

      char message[512];
      if (!input.link.link_up) {
        snprintf(message, sizeof(message),
                 "ec%d.s%u (%.*s): Port 0/IN has no link while Ethernet port %u "
                 "has an active link. Check for upstream cable connected to OUT. "
                 "DC operation may be unstable; startup continues.",
                 masterIndex, position, EC_MAX_STRING_LENGTH, info.name, port);
      } else {
        // ET1100-style receive timestamps can identify a nonzero ingress port
        // even with both cables connected. Compare within this slave only.
        // Zero/equal values are inconclusive. Unsigned subtraction handles
        // 32-bit rollover; ordering assumes a traversal shorter than 2^31 ns.
        // Older ESC latch modes may not expose the initial arrival at OUT, so
        // absence of this warning is NOT proof of correct wiring.
        const uint32_t earlierBy = input.receive_time - other.receive_time;
        if (input.link.loop_closed || !input.receive_time ||
            !other.receive_time || !earlierBy || earlierBy >= 0x80000000u) {
          continue;
        }
        snprintf(message, sizeof(message),
                 "ec%d.s%u (%.*s): Suspected swapped IN/OUT cables: Ethernet "
                 "port %u receive timestamp precedes port 0/IN by %u ns "
                 "(port0=%u, port%u=%u). Check upstream cable routing. "
                 "DC operation may be unstable; startup continues.",
                 masterIndex, position, EC_MAX_STRING_LENGTH, info.name, port,
                 static_cast<unsigned int>(earlierBy),
                 static_cast<unsigned int>(input.receive_time), port,
                 static_cast<unsigned int>(other.receive_time));
      }

      // Explicitly retain the startup warning even when console warnings are
      // disabled by the RT logger control word (the default is errors only).
      ecmcLogBufferLogWarning("%s", message);
      printf("WARNING: %s\n", message);
      ecmcRtLoggerLogWarning("WARNING: %s\n", message);
      break;  // One wiring warning per slave and activation.
    }
  }
}

void ecmcEc::warnEcPortWiring() {
  if (!portWiringCheckEnabled_) {
    return;
  }
  ::warnEcPortWiring(master_, masterIndex_, this);
}

int ecmcEc::setPortWiringCheckEnable(bool enable) {
  portWiringCheckEnabled_ = enable;
  return 0;
}

int ecmcEc::addStartupSdoU32SumCheck(int slave, int index1, int sub1, int index2,
                                       int sub2, int maxEach, int maxSum) {
  if (slave < 0 || slave > 0xffff || !findSlave(slave) ||
      index1 < 0 || index1 > 0xffff || index2 < 0 || index2 > 0xffff ||
      sub1 < 0 || sub1 > 0xff || sub2 < 0 || sub2 > 0xff ||
      (index1 == index2 && sub1 == sub2) || maxEach <= 0 || maxSum < maxEach)
    return ERROR_EC_SDO_CONFIG_CONFLICT;
  startupSdoU32SumChecks_.push_back({
    slave, {static_cast<uint16_t>(index1), static_cast<uint16_t>(index2)},
    {static_cast<uint8_t>(sub1), static_cast<uint8_t>(sub2)},
    static_cast<uint32_t>(maxEach), static_cast<uint32_t>(maxSum)
  });
  return 0;
}

int ecmcEc::validateStartupSdoU32Sums() {
  for (const auto &check : startupSdoU32SumChecks_) {
    auto *slave = findSlave(check.slave);
    if (!slave) {
      fprintf(stderr, "ERROR: ec%d.s%d: startup SDO sum check blocked activation. "
                      "The registered slave is missing from the configuration.\n",
              masterIndex_, check.slave);
      return ERROR_EC_SDO_STARTUP_SUM_CHECK;
    }
    uint32_t values[2] = {};
    for (int channel = 0; channel < 2; ++channel) {
      const auto index = check.indices[channel];
      const auto sub = check.subindices[channel];
      const auto address = (static_cast<uint64_t>(check.slave) << 24) |
                           (static_cast<uint64_t>(index) << 8) | sub;
      const auto *pending = sdoQueue_.latestStartupWrite(address);
      int resolved = 0;
      if (pending) {
        if (pending->target->startupIsU32()) {
          values[channel] = static_cast<uint32_t>(pending->value);
          resolved = 1;
        } else {
          resolved = -1;
        }
      } else {
        resolved = slave->startupU32(index, sub, values[channel]);
      }
      if (resolved == 0) {
        // An unconfigured channel can retain a nonzero current on the device.
        uint8_t bytes[4] = {};
        size_t received = 0;
        uint32_t abortCode = 0;
        if (!ecrt_master_sdo_upload(master_, check.slave, index, sub, bytes,
                                    sizeof(bytes), &received, &abortCode) &&
            received == sizeof(bytes)) {
          values[channel] = EC_READ_U32(bytes);
          resolved = 1;
        }
      }
      if (resolved != 1) {
        fprintf(stderr, "ERROR: ec%d.s%d: startup SDO sum check blocked activation. "
               "Cannot resolve U32 value at 0x%04x:%02x: %s. "
               "Check the slave and object address, or configure an explicit U32 startup value.\n",
               masterIndex_, check.slave, index, sub,
               resolved < 0 ? "last startup write is not a supported U32 value" :
                              "stored value could not be uploaded as four bytes");
        return ERROR_EC_SDO_STARTUP_SUM_CHECK;
      }
    }
    const auto sum = static_cast<unsigned long long>(values[0]) + values[1];
    if (values[0] > check.maxEach || values[1] > check.maxEach || sum > check.maxSum) {
      fprintf(stderr, "ERROR: ec%d.s%d: startup SDO sum check blocked activation. "
             "0x%04x:%02x=%u, 0x%04x:%02x=%u, total=%llu (limits: %u each, %u combined). "
             "Reduce the configured values and check for later component or autosave overrides. "
             "Verify that the selected limits match the installed hardware.\n",
             masterIndex_, check.slave, check.indices[0], check.subindices[0], values[0],
             check.indices[1], check.subindices[1], values[1], sum, check.maxEach, check.maxSum);
      return ERROR_EC_SDO_STARTUP_SUM_CHECK;
    }
  }
  return 0;
}

int ecmcEc::activate() {
  // Check the effective configuration before appending restored writes.
  const int sumError = validateStartupSdoU32Sums();
  if (sumError) return sumError;
  // Appended only here, after component/plugin configuration and autosave.
  // Verification follows EtherLab's startup downloads; it holds motion, not OP.
  const int startupError=sdoQueue_.prepareStartup();
  if (startupError) return startupError;
  if (sdoQueue_.startupRemaining()) {
    printf("SDO startup: activating EtherCAT with %zu download(s); readback verification starts as each target becomes operational. Motion/PLCs remain held until verification completes.\n",
           sdoQueue_.startupRemaining());
  }
  ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                             "%s/%s:%d: DEBUG: Activating master...\n",
                             __FILE__,
                             __FUNCTION__,
                             __LINE__);

  // DC configuration is immutable in runtime. Cache the master-level summary
  // once instead of inspecting every slave in the cyclic send path.
  cycleTiming_.dcConfigured = false;
  cycleTiming_.nominalPeriodNs = mcuPeriod > 0.0 ?
                                  static_cast<uint64_t>(mcuPeriod) : 0u;
  bool pendingTimingReads = false;
  for (int i = 0; i < slaveCounter_; ++i) {
    if (slaveArray_[i]) {
      slaveArray_[i]->setNominalTimingCycleNs(
        static_cast<uint32_t>(cycleTiming_.nominalPeriodNs));
      if (slaveArray_[i]->getDcConfig().configured) {
        cycleTiming_.dcConfigured = true;
      }
      slaveArray_[i]->discoverSmTiming();
      pendingTimingReads |= slaveArray_[i]->hasPendingTimingReads();
    }
  }

  if (ecrt_master_activate(master_)) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: ecrt_master_activate() failed (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_MASTER_ACTIVATE_FAILED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_MASTER_ACTIVATE_FAILED);
  }
  sdoQueue_.setRunning(true);

  timingRequiredDomains_.clear();
  for (int i = 0; i < domainCounter_; ++i) {
    auto *domain = domains_[i];
    if (!domain->getAllowOffline() && domain->getSize() > 0)
      timingRequiredDomains_.push_back(i);
  }
  timingStableSinceNs_ = timingLastHealthyRxNs_ = timingNextOpCheckNs_ = 0;
  timingAllRequiredOp_ = false;
  timingReadsReleased_.store(!pendingTimingReads, std::memory_order_release);

  ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                             "%s/%s:%d: DEBUG: Writing process data offsets to entries.\n",
                             __FILE__,
                             __FUNCTION__,
                             __LINE__);

  for (int slaveIndex = 0; slaveIndex < slaveCounter_; slaveIndex++) {
    ecmcEcSlave * const slave = slaveArray_[slaveIndex];
    if (slave == NULL) {
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave is NULL (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             ERROR_EC_MAIN_SLAVE_NULL);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_EC_MAIN_SLAVE_NULL);
    }

    // Activate all slaves and entries
    slave->activate();
  }

  return validate();
}

int ecmcEc::compileRegInfo() {
  // int entryCounter = 0;
  int ret = 0;

  // Write offstes to entries
  for (int slaveIndex = 0; slaveIndex < slaveCounter_; slaveIndex++) {
    ecmcEcSlave * const slave = slaveArray_[slaveIndex];
    if (slave == NULL) {
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave is NULL (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             ERROR_EC_MAIN_SLAVE_NULL);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_EC_MAIN_SLAVE_NULL);
    }

    ret = slave->compileRegInfo();

    if (ret) {
      return ret;
    }
  }

  for (int i = 0; i < ecMemMapArrayCounter_; i++) {
    if (ecMemMapArray_[i]) {
      ecMemMapArray_[i]->setDomainSize();
    }
  }

  return 0;
}

void ecmcEc::checkDomainsState() {
  // Default to OK and clear on first failing non-offline domain.
  domainsOK_ = true;
  const int domainCount = domainCounter_;
  for (int i = 0; i < domainCount; i++) {
    ecmcEcDomain *domain = domains_[i];
    const int tempStateOk = domain->checkState();

    if (domain->getAllowOffline()) {
      // ignore state if allowed offline
      continue;
    }
    domainsOK_ = domainsOK_ && tempStateOk;
  }

  // Set summary alarm for ethercat
  ecStatOk_ = domainsOK_;
}

bool ecmcEc::checkSlavesConfState() {
  if (!diag_) {
    slavesOK_ = true;
    return slavesOK_;
  }

  bool localSlavesOK = true;
  int  retVal        = 0;

  for (int i = 0; i < slaveCounter_; i++) {
    retVal = checkSlaveConfState(i);

    if (retVal && !getErrorID() && (appModeStat != ECMC_MODE_STARTUP)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Slave with bus position %d reports error (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        slaveArray_[i]->getSlaveBusPosition(),
        retVal);
      setErrorID(__FILE__, __FUNCTION__, __LINE__, retVal);
    }

    if (retVal) {
      localSlavesOK = false;
    }
  }

  if (localSlavesOK) {
    slavesOK_ = true;
  }

  return slavesOK_;
}

int ecmcEc::checkSlaveConfState(int slaveIndex) {
  if (!diag_) {
    return 0;
  }

  if ((slaveIndex >= EC_MAX_SLAVES) || (slaveIndex >= slaveCounter_)) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Invalid slave index (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
  }

  ecmcEcSlave * const slave = slaveArray_[slaveIndex];
  if (slave == NULL) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  int error = slave->checkConfigState();

  // If domain is allowed to be offline then slave also
  if (slave->getAllowOffline()) {
    return 0;
  }

  return error;
}

bool ecmcEc::checkState(void) {
  if (!diag_) {
    masterOK_ = true;
    return true;
  }

  bool slavesUp = checkSlavesConfState();

  if (!slavesUp) {
    return slavesUp;
  }

  ecrt_master_state(master_, &masterState_);

  // Build master status word
  statusWordMaster_ = 0;

  // bit 0
  statusWordMaster_ = statusWordMaster_ + masterState_.link_up;

  // bit 1..4
  statusWordMaster_ = statusWordMaster_ + (masterState_.al_states << 1);

  // 16..31
  statusWordMaster_ = statusWordMaster_ +
                      ((uint16_t)(masterState_.slaves_responding) << 16);

  if (masterState_.slaves_responding != masterStateOld_.slaves_responding) {
    ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                               "%s/%s:%d: DEBUG: %u slave(s) responding.\n",
                               __FILE__,
                               __FUNCTION__,
                               __LINE__,
                               masterState_.slaves_responding);
  }

  if (masterState_.link_up != masterStateOld_.link_up) {
    ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                               "%s/%s:%d: DEBUG: Master link is %s.\n",
                               __FILE__,
                               __FUNCTION__,
                               __LINE__,
                               masterState_.link_up ? "up" : "down");
  }
  masterLinkUp_ = masterState_.link_up;

  if (masterState_.al_states != masterStateOld_.al_states) {
    ECMC_RT_LOG_ETHERCAT_DEBUG(-1,
                               "%s/%s:%d: DEBUG: Application Layer state: 0x%x.\n",
                               __FILE__,
                               __FUNCTION__,
                               __LINE__,
                               masterState_.al_states);
  }
  masterAlStates_ = masterState_.al_states;

  masterStateOld_ = masterState_;

  if (!masterState_.link_up) {
    setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_LINK_DOWN);
    masterOK_ = false;
    return false;
  }

  if (static_cast<int>(masterState_.slaves_responding) < slaveCounter_) {
    if (getErrorID() != ERROR_EC_RESPOND_VS_CONFIG_SLAVES_MISSMATCH) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Responding slave count vs configured slave count mismatch (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_EC_RESPOND_VS_CONFIG_SLAVES_MISSMATCH);
      setErrorID(__FILE__,
                 __FUNCTION__,
                 __LINE__,
                 ERROR_EC_RESPOND_VS_CONFIG_SLAVES_MISSMATCH);
    }
    masterOK_ = false;
    return false;
  }

  if (masterState_.al_states != EC_AL_STATE_OP) {
    switch (masterState_.al_states) {
    case EC_AL_STATE_INIT:
      // Expected transient while the master is moving to OP.
      if (appModeStat != ECMC_MODE_STARTUP) {
        setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_AL_STATE_INIT);
      }
      masterOK_ = false;
      return false;

      break;

    case EC_AL_STATE_PREOP:
      // Expected transient while the master is moving to OP.
      if (appModeStat != ECMC_MODE_STARTUP) {
        setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_AL_STATE_PREOP);
      }
      masterOK_ = false;
      return false;

      break;

    case EC_AL_STATE_SAFEOP:
      // Expected transient while the master is moving to OP.
      if (appModeStat != ECMC_MODE_STARTUP) {
        setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_AL_STATE_SAFEOP);
      }
      masterOK_ = false;
      return false;

      break;
    }
  }

  masterOK_ = true;

  return masterOK_;
}

void ecmcEc::receive(timespec receiveTime, timespec timeOffset) {
  lastReceiveTimeNs_ = TIMESPEC2NS(timespecAdd(receiveTime, timeOffset));
  cycleTiming_.sequence++;
  cycleTiming_.receiveTimeNs = lastReceiveTimeNs_;

  ecrt_master_receive(master_);

  const int domainCount = domainCounter_;
  for (int i = 0; i < domainCount; i++) {
    domains_[i]->process();
  }

  if (!timingReadsReleased_.load(std::memory_order_relaxed)) {
    updateTimingDiscoveryGate(TIMESPEC2NS(receiveTime));
  }
  updateInputProcessImage();
  // Startup reads must follow EtherLab's startup list for the target slave.
  // The queue checks each target's configured slave, not the master's aggregate
  // AL states: unrelated, unconfigured slaves may legitimately remain PREOP.
  if (sdoQueue_.pending()) {
    const size_t remaining=sdoQueue_.startupRemaining();
    sdoQueue_.poll();
    if (remaining && !sdoQueue_.startupRemaining()) {
      if (sdoQueue_.startupError()) {
        if (sdoStartupFailureFatal_) {
          ecmcRtLoggerLogError("SDO startup verification failed (0x%x); fatal mode enabled, requesting IOC exit.\n",sdoQueue_.startupError());
          requestIocExitFromRt(EXIT_FAILURE);
        } else {
          ecmcRtLoggerLogError("SDO startup verification failed (0x%x); motion/PLCs remain held. Correct the cause and restart the IOC.\n",sdoQueue_.startupError());
        }
      }
      else ecmcRtLoggerLogInfo("SDO startup readback verified; normal startup readiness checks continue.\n");
    }
  }

  // Keep for later investigation in master->dc_ref_clock delay.
  //uint32_t time32=0;
  //uint32_t time32_2=0;
  //uint32_t low = (uint32_t)(lastSendTimeNs_ & 0xFFFFFFFFULL);
  //time32_2=ecrt_master_sync_monitor_process(master_);
  //ecrt_master_reference_clock_time(master_,&time32);
  //double diff =((double)low -(double)time32);
  //printf("sendTimeNs_low %u,  ref clock %u, diff %lf, sync %u \n", low,time32, diff,  time32_2);

}

void ecmcEc::send(timespec timeOffset) {
  timeOffset_ = timeOffset;

  // Write status hardware status to output
  if (statusOutputEntry_) {
    statusOutputEntry_->writeValue((uint64_t)(getErrorID() == 0));
  }

  updateCyclicEntryWrites();
  updateOutProcessImage();

  const int domainCount = domainCounter_;
  for (int i = 0; i < domainCount; i++) {
    domains_[i]->queue();
  }

  if (useClockRealtime_) {
    clock_gettime(CLOCK_REALTIME, &timeAbs_);
  } else {
    clock_gettime(CLOCK_MONOTONIC, &timeRel_);
    timeAbs_ = timespecAdd(timeRel_, timeOffset_);
  }

  lastSendTimeNs_ = TIMESPEC2NS(timeAbs_);
  cycleTiming_.applicationTimeNs = lastSendTimeNs_;
  cycleTiming_.domainsValid = domainsOK_ != 0;

  ecrt_master_application_time(master_, TIMESPEC2NS(timeAbs_));
  ecrt_master_sync_reference_clock(master_);
  ecrt_master_sync_slave_clocks(master_);

  // Keep for later investigation in master->dc_ref_clock delay.
  //ecrt_master_sync_monitor_queue(master_);

  ecrt_master_send(master_);

  // Update asyn time
  epicsTimeFromTimespec(&epicsTime_, &timeAbs_);
  asynPortDriver_->setTimeStamp(&epicsTime_);

  // Delay ecOK at startup for delayEcOKCycles_ after ecOK
  if (inStartupPhase_) {
    if (slavesOK_ && domainsOK_ && masterOK_) {
      startupCounter_++;
    }
  }

}

int ecmcEc::addCyclicEntryWrite(ecmcEcEntry *toEntry,
                                ecmcEcEntry *fromEntry,
                                bool force) {
  if (!toEntry || !fromEntry) {
    return ERROR_EC_MAIN_ENTRY_NULL;
  }

  if (!force && (toEntry->getDataType() != fromEntry->getDataType())) {
    return ERROR_EC_CYCLIC_ENTRY_DATATYPE_MISMATCH;
  }

  if ((toEntry->getDirection() != EC_DIR_OUTPUT) && !toEntry->getSimEntry()) {
    return ERROR_EC_CYCLIC_ENTRY_DESTINATION_NOT_OUTPUT;
  }

  int copyBits = std::min(toEntry->getBits(), fromEntry->getBits());
  uint64_t mask = copyBits >= 64 ? UINT64_MAX : (UINT64_C(1) << copyBits) - 1;
  cyclicEntryWrites_.push_back({toEntry, fromEntry, mask, copyBits, force});
  return 0;
}

int ecmcEc::reportCyclicEntryWrites() {
  printf("ec%d.cyclicWriteCount=%zu\n",
         masterIndex_,
         cyclicEntryWrites_.size());

  for (size_t i = 0; i < cyclicEntryWrites_.size(); i++) {
    const cyclicEntryWrite& write = cyclicEntryWrites_[i];
    printf("ec%d.cyclicWrite%zu.to=ec%d.s%d.%s\n",
           masterIndex_, i, masterIndex_,
           write.toEntry->getSlaveId(),
           write.toEntry->getIdentificationName().c_str());
    printf("ec%d.cyclicWrite%zu.from=ec%d.s%d.%s\n",
           masterIndex_, i, masterIndex_,
           write.fromEntry->getSlaveId(),
           write.fromEntry->getIdentificationName().c_str());
    printf("ec%d.cyclicWrite%zu.copyBits=%d\n",
           masterIndex_, i, write.copyBits);
    printf("ec%d.cyclicWrite%zu.force=%d\n",
           masterIndex_, i, write.force ? 1 : 0);
  }

  fflush(stdout);
  return 0;
}

int ecmcEc::getCyclicEntryWriteFlags(const void *data, int *copyBits) const {
  int flags = 0;
  int bits = 0;
  for (size_t i = 0; i < cyclicEntryWrites_.size(); i++) {
    bool matched = false;
    if (cyclicEntryWrites_[i].fromEntry->matchesValueBuffer(data)) {
      flags |= 1;  // Read by a cyclic write.
      matched = true;
    }
    if (cyclicEntryWrites_[i].toEntry->matchesValueBuffer(data)) {
      flags |= 2;  // Written by a cyclic write.
      matched = true;
    }
    if (matched && (!bits || (cyclicEntryWrites_[i].copyBits < bits))) {
      bits = cyclicEntryWrites_[i].copyBits;
    }
  }
  if (copyBits) {
    *copyBits = bits;
  }
  return flags;
}

void ecmcEc::updateCyclicEntryWrites() {
  const size_t writeCount = cyclicEntryWrites_.size();
  for (size_t i = 0; i < writeCount; i++) {
    cyclicEntryWrites_[i].fromEntry->copyValueTo(
      cyclicEntryWrites_[i].toEntry,
      cyclicEntryWrites_[i].mask);
  }
}

void  ecmcEc::setTimeOffest(timespec timeOffset) {
  timeOffset_ = timeOffset;
}

int ecmcEc::setDiagnostics(bool bDiag) {
  diag_ = bDiag;
  return 0;
}

int ecmcEc::addSDOWrite(uint16_t slavePosition,
                        uint16_t sdoIndex,
                        uint8_t  sdoSubIndex,
                        uint32_t writeValue,
                        int      byteSize) {
  ecmcEcSlave *slave = findSlave(slavePosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  return slave->addSDOWrite(sdoIndex, sdoSubIndex, writeValue, byteSize);
}

int ecmcEc::addSDOWriteDT(uint16_t       slavePosition,
                          uint16_t       sdoIndex,
                          uint8_t        sdoSubIndex,
                          const char    *value,
                          ecmcEcDataType dt) {
  ecmcEcSlave *slave = findSlave(slavePosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  return slave->addSDOWriteDT(sdoIndex, sdoSubIndex, value, dt);
}

int ecmcEc::writeSDO(uint16_t slavePosition,
                     uint16_t sdoIndex,
                     uint8_t  sdoSubIndex,
                     uint32_t value,
                     int      byteSize) {
  return ecmcEcSDO::write(master_,
                          slavePosition,
                          sdoIndex,
                          sdoSubIndex,
                          value,
                          (size_t)byteSize);
}

int ecmcEc::addSDOWriteComplete(uint16_t    slavePosition,
                                uint16_t    sdoIndex,
                                const char *dataBuffer,
                                int         byteSize) {
  ecmcEcSlave *slave = findSlave(slavePosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }
  return slave->addSDOWriteComplete(sdoIndex,
                                    dataBuffer,
                                    (size_t)byteSize);
}

int ecmcEc::addSDOWriteBuffer(uint16_t    slavePosition,
                              uint16_t    sdoIndex,
                              uint8_t     sdoSubIndex,
                              const char *dataBuffer,
                              int         byteSize) {
  ecmcEcSlave *slave = findSlave(slavePosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }
  return slave->addSDOWriteBuffer(sdoIndex,
                                  sdoSubIndex,
                                  dataBuffer,
                                  (size_t)byteSize);
}

int ecmcEc::readSDO(uint16_t  slavePosition,
                    uint16_t  sdoIndex,
                    uint8_t   sdoSubIndex,
                    int       byteSize,
                    uint32_t *value) {
  size_t bytesRead = 0;
  int    errorCode = ecmcEcSDO::read(master_,
                                     slavePosition,
                                     sdoIndex,
                                     sdoSubIndex,
                                     value,
                                     &bytesRead);

  if (errorCode) {
    return errorCode;
  }
  return 0;
}

int ecmcEc::readSoE(uint16_t slavePosition,  /**< Slave position. */
                    uint8_t  driveNo,  /**< Drive number. */
                    uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
                    size_t   byteSize,  /**< Size of data to write. */
                    uint8_t *value  /**< Pointer to data to write. */
                    ) {
  size_t   bytesRead = 0;
  uint16_t soeError  = 0;

  int errorCode = ecrt_master_read_idn(
    master_,     /**< EtherCAT master. */
    slavePosition,     /**< Slave position. */
    driveNo,     /**< Drive number. */
    idn,     /**< SoE IDN (see ecrt_slave_config_idn()). */
    value,     /**< Pointer to memory where the read data can be stored. */
    byteSize,     /**< Size of the memory \a target points to. */
    &bytesRead,     /**< Actual size of the received data. */
    &soeError     /**< Pointer to variable, where an SoE error code
                               can be stored. */
    );

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: SoE read failed with SoE error code 0x%x (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      soeError,
      errorCode);
  }

  return errorCode;
}

int ecmcEc::writeSoE(uint16_t slavePosition,  /**< Slave position. */
                     uint8_t  driveNo,  /**< Drive number. */
                     uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
                     size_t   byteSize,  /**< Size of data to write. */
                     uint8_t *value  /**< Pointer to data to write. */
                     ) {
  uint16_t soeError = 0;

  int errorCode = ecrt_master_write_idn(
    master_,     /**< EtherCAT master. */
    slavePosition,     /**< Slave position. */
    driveNo,     /**< Drive number. */
    idn,     /**< SoE IDN (see ecrt_slave_config_idn()). */
    value,     /**< Pointer to memory where the read data can be read. */
    byteSize,     /**< Size of the memory \a target points to. */
    &soeError     /**< Pointer to variable, where an SoE error code
                               can be stored. */
    );

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: SoE write failed with SoE error code 0x%x (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      soeError,
      errorCode);
  }

  return errorCode;
}

void ecmcEc::updateTimingDiscoveryGate(uint64_t receiveTimeNs) {
  constexpr uint64_t stableWindowNs = 100000000;
  // Catch-up cycles must not bridge a long interval without a PDO sample.
  const uint64_t maxGapNs = static_cast<uint64_t>(std::max(5000000.0, 3.0 * mcuPeriod));
  constexpr uint64_t opCheckIntervalNs = 10000000;
  bool ready = true;
  // Reuse the raw working counters sampled by checkDomainsState() at the
  // end of the preceding receive phase instead of polling the domains twice.
  for (const int index : timingRequiredDomains_) {
    if (!domains_[index]->hasCompleteWorkingCounter()) {
      ready = false;
      break;
    }
  }
  const bool checkedOp = receiveTimeNs >= timingNextOpCheckNs_;
  if (checkedOp) {
    ec_master_state_t masterState = {};
    ecrt_master_state(master_, &masterState);
    timingAllRequiredOp_ = masterState.link_up;
    for (int i = 0; timingAllRequiredOp_ && i < slaveCounter_; ++i) {
      auto *slave = slaveArray_[i];
      if (!slave || slave->getAllowOffline()) continue;
      const auto state = slave->readStartupState();
      timingAllRequiredOp_ = state.online && state.operational &&
                             state.al_state == EC_AL_STATE_OP;
    }
    timingNextOpCheckNs_ = receiveTimeNs + opCheckIntervalNs;
  }
  ready &= timingAllRequiredOp_;
  if (!ready) {
    timingStableSinceNs_ = timingLastHealthyRxNs_ = 0;
    return;
  }
  if (!timingStableSinceNs_ ||
      receiveTimeNs - timingLastHealthyRxNs_ > maxGapNs) {
    timingStableSinceNs_ = receiveTimeNs;
  }
  timingLastHealthyRxNs_ = receiveTimeNs;
  if (checkedOp && receiveTimeNs - timingStableSinceNs_ >= stableWindowNs)
    timingReadsReleased_.store(true, std::memory_order_release);
}

int ecmcEc::updateInputProcessImage() {
  const bool allowTimingReads = timingReadsReleased_.load(std::memory_order_relaxed);
  const int slaveCount = slaveCounter_;
  for (int i = 0; i < slaveCount; i++) {
    auto * const slave = slaveArray_[i];
    if (slave->needsRtInputUpdate()) {
      slave->updateInputProcessImage(allowTimingReads);
    }
  }

  const int memMapCount = ecMemMapRtInputCounter_;
  for (int i = 0; i < memMapCount; i++) {
    ecMemMapRtInput_[i]->updateInputProcessImage();
  }

  return 0;
}

int ecmcEc::updateOutProcessImage() {
  const int slaveCount = slaveCounter_;
  for (int i = 0; i < slaveCount; i++) {
    auto * const slave = slaveArray_[i];
    if (slave->hasRtOutputEntries()) {
      slave->updateOutProcessImage();
    }
  }

  const int memMapCount = ecMemMapRtOutputCounter_;
  for (int i = 0; i < memMapCount; i++) {
    ecMemMapRtOutput_[i]->updateOutProcessImage();
  }

  // I/O intr to EPCIS.
  if (asynPortDriver_) {
    ecAsynParams_[ECMC_ASYN_EC_PAR_MASTER_STAT_ID]->refreshParamRT(0);

    // Always update ec ok param
    ecAsynParams_[ECMC_ASYN_EC_STAT_OK_ID]->refreshParamRT(1);

    const int domainCount = domainCounter_;
    for (int i = 0; i < domainCount; i++) {
      domains_[i]->updateAsyn();
    }
  }
  return 0;
}

int ecmcEc::addEntry(
  uint16_t       position,     // Slave position.
  uint32_t       vendorId,     // Expected vendor ID.
  uint32_t       productCode,  // Expected product code.
  ec_direction_t direction,
  uint8_t        syncMangerIndex,
  uint16_t       pdoIndex,
  uint16_t       entryIndex,
  uint8_t        entrySubIndex,
  ecmcEcDataType dt,
  std::string    id,
  int            useInRealTime,
  bool           useExistingMapping,
  bool           registerByPosition,
  unsigned int   entryPosition) {
  // Ensure master can support datatype
  if (!validEntryType(dt)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Data type is not supported for current installed master. Please upgrade to newer ethercat master version (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_DATATYPE_NOT_VALID);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_EC_DATATYPE_NOT_VALID);
  }

  ecmcEcSlave *slave = findSlave(position);

  if (slave == NULL) {
    int slaveIndex = addSlave(0, position, vendorId, productCode);

    if (slaveIndex < 0) {  // Error
      return -slaveIndex;
    }
    slave = slaveArray_[slaveIndex];  // last added slave
  }

  int errorCode = slave->addEntry(direction,
                                  syncMangerIndex,
                                  pdoIndex,
                                  entryIndex,
                                  entrySubIndex,
                                  dt,
                                  id,
                                  useInRealTime,
                                  useExistingMapping,
                                  registerByPosition,
                                  entryPosition);

  if (errorCode) {
    return errorCode;
  }
  entryCounter_++;

  ecAsynParams_[ECMC_ASYN_EC_PAR_ENTRY_COUNT_ID]->refreshParam(1);
  asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                      ECMC_ASYN_DEFAULT_ADDR);

  return 0;
}

int ecmcEc::addEntryAlias(uint16_t    position,
                          std::string entryId,
                          std::string alias) {
  ecmcEcSlave *slave = findSlave(position);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave with busposition %d not found (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           position,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  int errorCode = validateLocalEcEntryAliasId(entryId);

  if (errorCode) {
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }

  errorCode = validateLocalEcEntryAliasId(alias);

  if (errorCode) {
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
  }

  errorCode = slave->addEntryAlias(entryId, alias);

  if (errorCode) {
    return errorCode;
  }

  if (asynPortDriver_) {
    char targetName[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
    char aliasName[EC_MAX_OBJECT_PATH_CHAR_LENGTH];
    unsigned int targetCount = snprintf(targetName,
                                        sizeof(targetName),
                                        ECMC_EC_STR "%d." ECMC_SLAVE_CHAR "%d.%s",
                                        masterIndex_,
                                        position,
                                        entryId.c_str());
    unsigned int aliasCount = snprintf(aliasName,
                                       sizeof(aliasName),
                                       ECMC_EC_STR "%d." ECMC_SLAVE_CHAR "%d.%s",
                                       masterIndex_,
                                       position,
                                       alias.c_str());

    if ((targetCount >= sizeof(targetName) - 1) ||
        (aliasCount >= sizeof(aliasName) - 1)) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Failed to generate EtherCAT entry alias name. Buffer too small (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_EC_ALIAS_TO_LONG);
      return setErrorID(__FILE__,
                        __FUNCTION__,
                        __LINE__,
                        ERROR_EC_ALIAS_TO_LONG);
    }

    errorCode = asynPortDriver_->addParamAlias(targetName, aliasName);
    if (errorCode) {
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
  }

  return 0;
}

/*
* Check if valid entry type for the installed master
*
*/
bool ecmcEc::validEntryType(ecmcEcDataType dt) {
  switch (dt) {
  case ECMC_EC_NONE:
    return 1;

    break;

  case ECMC_EC_B1:
    return 1;

    break;

  case ECMC_EC_B2:
    return 1;

    break;

  case ECMC_EC_B3:
    return 1;

    break;

  case ECMC_EC_B4:
    return 1;

    break;

  case ECMC_EC_U8:
    return 1;

    break;

  case ECMC_EC_S8:
    return 1;

    break;

  case ECMC_EC_S8_TO_U8:
    return 1;

    break;

  case ECMC_EC_U16:
    return 1;

    break;

  case ECMC_EC_S16:
    return 1;

    break;

  case ECMC_EC_S16_TO_U16:
    return 1;

    break;

  case ECMC_EC_U32:
    return 1;

    break;

  case ECMC_EC_S32:
    return 1;

    break;

  case ECMC_EC_S32_TO_U32:
    return 1;

    break;

  case ECMC_EC_U64:
#ifdef EC_READ_U64
    return 1;

#else // ifdef EC_READ_U64
    return 0;

#endif // ifdef EC_READ_U64
    break;

  case ECMC_EC_S64:
#ifdef EC_READ_S64
    return 1;

#else // ifdef EC_READ_S64
    return 0;

#endif // ifdef EC_READ_S64
    break;

  case ECMC_EC_S64_TO_U64:
#ifdef EC_READ_S64
    return 1;
#else // ifdef EC_READ_S64
    return 0;
#endif // ifdef EC_READ_S64
    break;

  case ECMC_EC_F32:
#ifdef EC_READ_REAL
    return 1;

#else // ifdef EC_READ_REAL
    return 0;

#endif // ifdef EC_READ_REAL
    break;

  case ECMC_EC_F64:
#ifdef EC_READ_LREAL
    return 1;

#else // ifdef EC_READ_LREAL
    return 0;

#endif // ifdef EC_READ_LREAL
    break;

  default:
    return 0;

    break;
  }
  return 0;
}

ecmcEcSlave * ecmcEc::findSlave(int busPosition) {
  if (busPosition == -1) {
    return simSlave_;
  }

  if (busPosition >= 0 &&
      static_cast<size_t>(busPosition) < slavesByBusPosition_.size()) {
    return slavesByBusPosition_[busPosition];
  }
  return NULL;
}

int ecmcEc::findSlaveIndex(int busPosition, int *slaveIndex) {
  if (busPosition == -1) {
    *slaveIndex = busPosition;
    return 0;
  }

  for (int i = 0; i < slaveCounter_; i++) {
    ecmcEcSlave * const slave = slaveArray_[i];
    if (slave != NULL) {
      if (slave->getSlaveBusPosition() == busPosition) {
        *slaveIndex = i;
        return 0;
      }
    }
  }
  ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave is NULL (0x%x).\n",
         __FILE__,
         __FUNCTION__,
         __LINE__,
         ERROR_EC_MAIN_SLAVE_NULL);
  return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                    ERROR_EC_MAIN_SLAVE_NULL);
}

int ecmcEc::statusOK() {
  if (!diag_ || allowOffline_) {
    return 1;
  }

  const bool ecReady = slavesOK_ && domainsOK_ && masterOK_;

  // Auto reset error at startup
  const int delayEcOKCycles = delayEcOKCycles_ >= 0 ? delayEcOKCycles_ :
                              static_cast<int>(mcuFrequency);
  if (inStartupPhase_) {
    if (ecReady) {
      if (startupCounter_ > delayEcOKCycles) {
        inStartupPhase_ = false;
        errorReset();
      }
    } else {
      startupCounter_ = 0;
    }
  }

  // printf("slavesOK_ %d domainsOK_ %d masterOK_ %d inStartupPhase_%d\n",slavesOK_,domainsOK_,masterOK_,inStartupPhase_);
  return ecReady && !inStartupPhase_;
}

int ecmcEc::setDomainFailedCyclesLimitInterlock(int cycles) {
  domainFailCyclesLimit_ = cycles;

  if (domainCounter_ == 0) {
    return 0;
  }

  const int domainCount = domainCounter_;
  for (int i = 0; i < domainCount; i++) {
    domains_[i]->setFailedCyclesLimitInterlock(cycles);
  }
  return 0;
}

void ecmcEc::slowExecute() {
  ECMC_RT_LOG_ETHERCAT_DEBUG(
    -1,
    "%s/%s:%d: DEBUG: MasterOK: %d, SlavesOK: %d, DomainOK: %d, Error Code:0x%x .\n",
    __FILE__,
    __FUNCTION__,
    __LINE__,
    masterOK_,
    slavesOK_,
    domainsOK_,
    getErrorID());

  const int domainCount = domainCounter_;
  for (int i = 0; i < domainCount; i++ ) {
    domains_[i]->slowExecute();
  }
  for (int i = 0; i < slaveCounter_; ++i) {
    auto * const slave = slaveArray_[i];
    if (slave && slave->hasDirtyTimingAsyn()) {
      slave->refreshTimingAsyn();
    }
  }
}

bool ecmcEc::timingStartupReady() const {
  for (int i = 0; i < slaveCounter_; ++i) {
    auto *slave = slaveArray_[i];
    if (slave && !slave->getAllowOffline() && !slave->timingStartupReady())
      return false;
  }
  return true;
}

namespace {
void startupDiagnostic(bool realtime, const char *format, ...) {
  char message[192];
  va_list args;
  va_start(args, format);
  vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  if (realtime) {
    ecmcRtLoggerLogError("%s", message);
  } else {
    LOGERR("%s", message);
  }
}

const char *startupAlState(unsigned int state) {
  switch (state & 0xfu) {
  case EC_AL_STATE_INIT: return "INIT";
  case EC_AL_STATE_PREOP: return "PREOP";
  case EC_AL_STATE_SAFEOP: return "SAFEOP";
  case EC_AL_STATE_OP: return "OP";
  default: return "unknown";
  }
}
}  // namespace

void ecmcEc::reportStartupBlockers(bool realtime) const {
  if (!master_) return;

  ec_master_state_t masterState = {};
  ecrt_master_state(master_, &masterState);
  const bool readsReleased = timingReadsReleased_.load(std::memory_order_acquire);
  startupDiagnostic(realtime, "EtherCAT startup ec%d: link=%s, responding=%u, AL=0x%x, timing reads released=%d.\n",
                    masterIndex_, masterState.link_up ? "up" : "down",
                    masterState.slaves_responding, masterState.al_states, readsReleased);
  if (!realtime) {
    ec_master_info_t info = {};
    if (ecrt_master(master_, &info) == 0 && info.scan_busy)
      startupDiagnostic(false, "EtherCAT startup ec%d: master scan still busy.\n", masterIndex_);
  }

  for (int i = 0; i < slaveCounter_; ++i) {
    auto *slave = slaveArray_[i];
    if (!slave || slave->getAllowOffline()) continue;
    const auto state = slave->readStartupState();
    const bool operational = state.online && state.operational && state.al_state == EC_AL_STATE_OP;
    const bool timingReady = slave->timingStartupReady();
    if (operational && timingReady) continue;

    const int position = slave->getSlaveBusPosition();
    const char *waitingFor = !state.online ? "slave offline" :
      !operational ? "configured slave not in OP" :
      readsReleased ? "internal timing reads" : "required slaves OP and stable PDOs";
    startupDiagnostic(realtime, "EtherCAT startup ec%d.s%d: %s, AL=0x%x (%s), online=%u, operational=%u.\n",
                      masterIndex_, position, waitingFor, state.al_state,
                      startupAlState(state.al_state), state.online, state.operational);
    if (!realtime && state.online) {
      ec_slave_info_t info = {};
      if (ecrt_master_get_slave(master_, position, &info) == 0) {
        startupDiagnostic(false, "EtherCAT startup ec%d.s%d: %.64s, slave AL=0x%x, error flag=%u.\n",
                          masterIndex_, position, info.name,
                          static_cast<unsigned int>(info.al_state),
                          static_cast<unsigned int>(info.error_flag));
      }
    }
  }
  for (const int index : timingRequiredDomains_) {
    ec_domain_state_t state = {};
    ecrt_domain_state(domains_[index]->getDomain(), &state);
    if (state.wc_state != EC_WC_COMPLETE) {
      startupDiagnostic(realtime, "EtherCAT startup ec%d domain %d: PDO working counter=%u, state=%u (incomplete).\n",
                        masterIndex_, index, state.working_counter,
                        static_cast<unsigned int>(state.wc_state));
    }
  }
}

void ecmcEc::resetStartupCommunicationErrors() {
  for (int i = 0; i < slaveCounter_; ++i) {
    if (!slaveArray_[i]) {
      continue;
    }
    const int error = slaveArray_[i]->getErrorID();
    if (error == ERROR_EC_SLAVE_NOT_OPERATIONAL ||
        error == ERROR_EC_SLAVE_NOT_ONLINE) {
      slaveArray_[i]->errorReset();
    }
  }
  if (getErrorID() == ERROR_EC_SLAVE_NOT_OPERATIONAL ||
      getErrorID() == ERROR_EC_SLAVE_NOT_ONLINE) {
    errorReset();
  }
}

int ecmcEc::reset() {
  ecrt_master_reset(master_);
  return 0;
}

timespec ecmcEc::timespecAdd(timespec time1, timespec time2) {
  timespec result;

  if ((time1.tv_nsec + time2.tv_nsec) >= MCU_NSEC_PER_SEC) {
    result.tv_sec  = time1.tv_sec + time2.tv_sec + 1;
    result.tv_nsec = time1.tv_nsec + time2.tv_nsec - MCU_NSEC_PER_SEC;
  } else {
    result.tv_sec  = time1.tv_sec + time2.tv_sec;
    result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
  }
  return result;
}

int ecmcEc::addMemMap(uint16_t       startEntryBusPosition,
                      std::string    startEntryIDString,
                      int            byteSize,
                      ec_direction_t direction,
                      ecmcEcDataType dt,
                      std::string    memMapIDString) {
  ecmcEcSlave *slave = findSlave(startEntryBusPosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave with busposition %d not found (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           startEntryBusPosition,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  if (ecMemMapArrayCounter_ >= EC_MAX_MEM_MAPS) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Adding ecMemMap failed. Array full (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MEM_MAP_INDEX_OUT_OF_RANGE);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MEM_MAP_INDEX_OUT_OF_RANGE);
  }

  ecmcEcEntry *entry = slave->findEntry(startEntryIDString);

  if (!entry) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Adding ecMemMap failed. Start entry not found (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MEM_MAP_START_ENTRY_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MEM_MAP_START_ENTRY_NULL);
  }

  ecMemMapArray_[ecMemMapArrayCounter_] = new ecmcEcMemMap(asynPortDriver_,
                                                           masterIndex_,
                                                           startEntryBusPosition,
                                                           currentDomain_,
                                                           entry,
                                                           byteSize,
                                                           direction,
                                                           dt,
                                                           memMapIDString);

  if (!ecMemMapArray_[ecMemMapArrayCounter_]) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Adding ecMemMap failed. New ecmcEcMemMap fail (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MEM_MAP_NULL);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__, ERROR_EC_MEM_MAP_NULL);
  }

  ecMemMapArrayCounter_++;
  if (direction == EC_DIR_INPUT) {
    ecMemMapRtInput_[ecMemMapRtInputCounter_] =
      ecMemMapArray_[ecMemMapArrayCounter_ - 1];
    ecMemMapRtInputCounter_++;
  } else if (direction == EC_DIR_OUTPUT) {
    ecMemMapRtOutput_[ecMemMapRtOutputCounter_] =
      ecMemMapArray_[ecMemMapArrayCounter_ - 1];
    ecMemMapRtOutputCounter_++;
  }
  ecAsynParams_[ECMC_ASYN_EC_PAR_MEMMAP_COUNT_ID]->refreshParam(1);
  asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                      ECMC_ASYN_DEFAULT_ADDR);                          // also for memmap and ecEntry

  return ecMemMapArray_[ecMemMapArrayCounter_ - 1]->getErrorID();
}

int ecmcEc::addDataItem(uint16_t       startEntryBusPosition,
                        std::string    startEntryIDString,
                        int            entryByteOffset,
                        int            entryBitOffset,
                        ec_direction_t direction,
                        ecmcEcDataType dt,
                        std::string    id) {
  ecmcEcSlave *slave = findSlave(startEntryBusPosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave with busposition %d not found (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           startEntryBusPosition,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  ecmcEcEntry *entry = slave->findEntry(startEntryIDString);

  if (!entry) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Adding ecDataItem failed. Start entry not found (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MEM_MAP_START_ENTRY_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MEM_MAP_START_ENTRY_NULL);
  }

  int errorCode = slave->addDataItem(entry,
                                     entryByteOffset,
                                     entryBitOffset,
                                     direction,
                                     dt,
                                     id);

  if (errorCode) {
    return errorCode;
  }

  entryCounter_++;

  ecAsynParams_[ECMC_ASYN_EC_PAR_ENTRY_COUNT_ID]->refreshParam(1);
  asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                      ECMC_ASYN_DEFAULT_ADDR);

  return 0;
}

ecmcEcMemMap * ecmcEc::findMemMap(std::string name) {
  ecmcEcMemMap *temp = NULL;

  for (int i = 0; i < ecMemMapArrayCounter_; i++) {
    if (ecMemMapArray_[i]) {
      if (ecMemMapArray_[i]->getIdentificationName().compare(name) == 0) {
        temp = ecMemMapArray_[i];
        break;
      }
    }
  }
  return temp;
}

int ecmcEc::findMemMapId(std::string name) {
  int temp = -1;

  for (int i = 0; i < ecMemMapArrayCounter_; i++) {
    if (ecMemMapArray_[i]) {
      if (ecMemMapArray_[i]->getIdentificationName().compare(name) == 0) {
        temp = i;
        break;
      }
    }
  }
  return temp;
}

ecmcEcMemMap * ecmcEc::getMemMap(int index) {
  if ((index < 0) || (index >= ecMemMapArrayCounter_)) {
    return NULL;
  }

  return ecMemMapArray_[index];
}

int ecmcEc::setEcStatusOutputEntry(ecmcEcEntry *entry) {
  statusOutputEntry_ = entry;
  return 0;
}

int ecmcEc::initAsyn(ecmcAsynPortDriver *asynPortDriver) {
  char buffer[EC_MAX_OBJECT_PATH_CHAR_LENGTH];

  // Master status
  unsigned int charCount = snprintf(buffer,
                                    sizeof(buffer),
                                    ECMC_EC_STR "%d." ECMC_ASYN_EC_PAR_MASTER_STAT_NAME,
                                    masterIndex_);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to generate alias. Buffer to small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW);
    return ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW;
  }
  char *name                  = buffer;
  ecmcAsynDataItem *paramTemp = NULL;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t *)&(statusWordMaster_),
                                                sizeof(statusWordMaster_),
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->addSupportedAsynType(asynParamInt32);
  paramTemp->addSupportedAsynType(asynParamUInt32Digital);
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  ecAsynParams_[ECMC_ASYN_EC_PAR_MASTER_STAT_ID] = paramTemp;

  // Slave Counter
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_EC_STR "%d." ECMC_ASYN_EC_PAR_SLAVE_COUNT_NAME,
                       masterIndex_);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to generate alias. Buffer to small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW);
    return ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW;
  }
  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t *)&(slaveCounter_),
                                                sizeof(slaveCounter_),
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->refreshParam(1);
  ecAsynParams_[ECMC_ASYN_EC_PAR_SLAVE_COUNT_ID] = paramTemp;

  // Mem map counter
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_EC_STR "%d." ECMC_ASYN_EC_PAR_MEMMAP_COUNT_NAME,
                       masterIndex_);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to generate alias. Buffer to small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW);
    return ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW;
  }
  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t *)&(
                                                  ecMemMapArrayCounter_),
                                                sizeof(ecMemMapArrayCounter_),
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  ecAsynParams_[ECMC_ASYN_EC_PAR_MEMMAP_COUNT_ID] = paramTemp;

  // Entry counter
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_EC_STR "%d." ECMC_ASYN_EC_PAR_ENTRY_COUNT_NAME,
                       masterIndex_);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to generate alias. Buffer to small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW);
    return ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW;
  }
  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t *)&(entryCounter_),
                                                sizeof(entryCounter_),
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  ecAsynParams_[ECMC_ASYN_EC_PAR_ENTRY_COUNT_ID] = paramTemp;

  // ec<id>.ok
  charCount = snprintf(buffer,
                       sizeof(buffer),
                       ECMC_EC_STR "%d." ECMC_ASYN_EC_STAT_OK_NAME,
                       masterIndex_);

  if (charCount >= sizeof(buffer) - 1) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to generate alias. Buffer to small (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW);
    return ERROR_EC_REG_ASYN_PAR_BUFFER_OVERFLOW;
  }
  name      = buffer;
  paramTemp = asynPortDriver_->addNewAvailParam(name,
                                                asynParamInt32,
                                                (uint8_t *)&(ecStatOk_),
                                                sizeof(ecStatOk_),
                                                ECMC_EC_S32,
                                                0);

  if (!paramTemp) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Add create default parameter for %s failed.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      name);
    return ERROR_MAIN_ASYN_CREATE_PARAM_FAIL;
  }
  paramTemp->addSupportedAsynType(asynParamInt32);
  paramTemp->addSupportedAsynType(asynParamUInt32Digital);
  paramTemp->setAllowWriteToEcmc(false);
  paramTemp->refreshParam(1);
  ecAsynParams_[ECMC_ASYN_EC_STAT_OK_ID] = paramTemp;

  asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                      ECMC_ASYN_DEFAULT_ADDR);

  return 0;
}

int ecmcEc::printAllConfig() {
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  ec_sync_info_t   syncInfo;
  ec_pdo_info_t    pdoInfo;
  ec_pdo_entry_info_t pdoEntryInfo;
  int slaveLoopIndex   = 0;
  int syncManLoopIndex = 0;
  int pdoLoopIndex     = 0;
  int entryLoopIndex   = 0;
  int slaveCount       = 0;
  int syncManCount     = 0;
  int pdoCount         = 0;
  int entryCount       = 0;

  if (!master_) {
    ecmcRtLoggerLogInfo("%s/%s:%d: INFO: No EtherCAT master selected.\n",
            __FILE__,
            __FUNCTION__,
            __LINE__);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  ecmcRtLoggerLogInfo("ec%d.slaveCount=%d\n", masterIndex_, masterInfo.slave_count);

  // Slave loop
  slaveCount = masterInfo.slave_count;

  for (slaveLoopIndex = 0; slaveLoopIndex < slaveCount; slaveLoopIndex++) {
    errorCode = ecrt_master_get_slave(master_, slaveLoopIndex, &slaveInfo);

    if (errorCode) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        errorCode);
      return 0;
    }
    ecmcRtLoggerLogInfo("ec%d.s%d.position=%d\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.position);
    ecmcRtLoggerLogInfo("ec%d.s%d.syncManCount=%d\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.sync_count);
    ecmcRtLoggerLogInfo("ec%d.s%d.alias=%d\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.alias);
    ecmcRtLoggerLogInfo("ec%d.s%d.vendorId=0x%x\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.vendor_id);
    ecmcRtLoggerLogInfo("ec%d.s%d.revisionNum=0x%x\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.revision_number);
    ecmcRtLoggerLogInfo("ec%d.s%d.productCode=0x%x\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.product_code);
    ecmcRtLoggerLogInfo("ec%d.s%d.serial_number=0x%x\n",
            masterIndex_,
            slaveLoopIndex,
            slaveInfo.serial_number);

    // Sync manager loop
    syncManCount = slaveInfo.sync_count;

    for (syncManLoopIndex = 0;
         syncManLoopIndex < syncManCount;
         syncManLoopIndex++) {
      errorCode = ecrt_master_get_sync_manager(master_,
                                               slaveLoopIndex,
                                               syncManLoopIndex,
                                               &syncInfo);

      if (errorCode) {
        ecmcRtLoggerLogError(
          "%s/%s:%d: ERROR: Function ecrt_master_get_sync_manager() failed with error code 0x%x.\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          errorCode);
        return 0;
      }
      ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdoCount=%d\n",
              masterIndex_,
              slaveLoopIndex,
              syncManLoopIndex,
              syncInfo.n_pdos);
      ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.direction=%s\n",
              masterIndex_,
              slaveLoopIndex,
              syncManLoopIndex,
              syncInfo.dir == 1 ? "Output" : "Input");
      ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.watchDogMode=%s\n",
              masterIndex_,
              slaveLoopIndex,
              syncManLoopIndex,
              syncInfo.watchdog_mode ==
              0 ? "Default" : (syncInfo.watchdog_mode ==
                               1 ? "Enabled" : "Disabled"));

      // Pdo loop
      pdoCount = syncInfo.n_pdos;

      for (pdoLoopIndex = 0; pdoLoopIndex < pdoCount; pdoLoopIndex++) {
        errorCode = ecrt_master_get_pdo(master_,
                                        slaveLoopIndex,
                                        syncManLoopIndex,
                                        pdoLoopIndex,
                                        &pdoInfo);

        if (errorCode) {
          ecmcRtLoggerLogError(
            "%s/%s:%d: ERROR: Function ecrt_master_get_pdo() failed with error code 0x%x.\n",
            __FILE__,
            __FUNCTION__,
            __LINE__,
            errorCode);
          return 0;
        }
        ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdo%d.index=0x%x\n",
                masterIndex_,
                slaveLoopIndex,
                syncManLoopIndex,
                pdoLoopIndex,
                pdoInfo.index);
        ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdo%d.entryCount=%d\n",
                masterIndex_,
                slaveLoopIndex,
                syncManLoopIndex,
                pdoLoopIndex,
                pdoInfo.n_entries);

        // Entry loop
        entryCount = pdoInfo.n_entries;

        for (entryLoopIndex = 0; entryLoopIndex < entryCount;
             entryLoopIndex++) {
          errorCode = ecrt_master_get_pdo_entry(master_,
                                                slaveLoopIndex,
                                                syncManLoopIndex,
                                                pdoLoopIndex,
                                                entryLoopIndex,
                                                &pdoEntryInfo);

          if (errorCode) {
            ecmcRtLoggerLogError(
              "%s/%s:%d: ERROR: Function ecrt_master_get_pdo_entry() failed with error code 0x%x.\n",
              __FILE__,
              __FUNCTION__,
              __LINE__,
              errorCode);
            return 0;
          }
          ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdo%d.e%d.index=0x%x\n",
                  masterIndex_,
                  slaveLoopIndex,
                  syncManLoopIndex,
                  pdoLoopIndex,
                  entryLoopIndex,
                  pdoEntryInfo.index);
          ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdo%d.e%d.subIndex=0x%x\n",
                  masterIndex_,
                  slaveLoopIndex,
                  syncManLoopIndex,
                  pdoLoopIndex,
                  entryLoopIndex,
                  pdoEntryInfo.subindex);
          ecmcRtLoggerLogInfo("ec%d.s%d.sm%d.pdo%d.e%d.bitLength=0x%x\n",
                  masterIndex_,
                  slaveLoopIndex,
                  syncManLoopIndex,
                  pdoLoopIndex,
                  entryLoopIndex,
                  pdoEntryInfo.bit_length);
        }
      }
    }
  }

  return 0;
}

int ecmcEc::printSlaveConfig(int slaveIndex) {
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  ec_sync_info_t   syncInfo;
  ec_pdo_info_t    pdoInfo;
  ec_pdo_entry_info_t pdoEntryInfo;
  int syncManLoopIndex = 0;
  int pdoLoopIndex     = 0;
  int entryLoopIndex   = 0;
  int slaveCount       = 0;
  int syncManCount     = 0;
  int pdoCount         = 0;
  int entryCount       = 0;

  if (!master_) {
    ecmcRtLoggerLogInfo("%s/%s:%d: INFO: No EtherCAT master selected.\n",
            __FILE__,
            __FUNCTION__,
            __LINE__);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  ecmcRtLoggerLogInfo("ec%d.slaveCount=%d\n", masterIndex_, masterInfo.slave_count);

  // Slave loop
  slaveCount = masterInfo.slave_count;

  if (slaveIndex >= slaveCount) {
    ecmcRtLoggerLogInfo("%s/%s:%d: INFO: Slave index out of range.\n",
            __FILE__,
            __FUNCTION__,
            __LINE__);
    return 0;
  }

  errorCode = ecrt_master_get_slave(master_, slaveIndex, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  printf("#############################################\n");
  printf("# Auto generated configuration file\n");
  printf("# Slave information:\n");
  printf("#   position = %d \n",       slaveInfo.position);
  printf("#   alias = %d \n",          slaveInfo.alias);
  printf("#   vendor ID = %d \n",      slaveInfo.vendor_id);
  printf("#   product code = %d \n",   slaveInfo.product_code);
  printf("#   revison number = %d \n", slaveInfo.revision_number);
  printf("#   serial number = %d \n",  slaveInfo.serial_number);
  printf("#############################################\n");

  ecmcEcSlave *configuredSlave = findSlave(slaveInfo.position);
  if (configuredSlave) {
    configuredSlave->printDcTiming();
    printf("#############################################\n");
  }

  // Sync manager loop
  syncManCount = slaveInfo.sync_count;

  for (syncManLoopIndex = 0;
       syncManLoopIndex < syncManCount;
       syncManLoopIndex++) {
    errorCode = ecrt_master_get_sync_manager(master_,
                                             slaveIndex,
                                             syncManLoopIndex,
                                             &syncInfo);

    if (errorCode) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Function ecrt_master_get_sync_manager() failed with error code 0x%x.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        errorCode);
      return 0;
    }

    printf("# Configuration for sync manager %d\n", syncManLoopIndex);

    // Pdo loop
    pdoCount = syncInfo.n_pdos;

    for (pdoLoopIndex = 0; pdoLoopIndex < pdoCount; pdoLoopIndex++) {
      errorCode = ecrt_master_get_pdo(master_,
                                      slaveIndex,
                                      syncManLoopIndex,
                                      pdoLoopIndex,
                                      &pdoInfo);

      if (errorCode) {
        ecmcRtLoggerLogError(
          "%s/%s:%d: ERROR: Function ecrt_master_get_pdo() failed with error code 0x%x.\n",
          __FILE__,
          __FUNCTION__,
          __LINE__,
          errorCode);
        return 0;
      }
      printf("# Configuration for pdoIndex 0x%x\n", pdoInfo.index);

      // Entry loop
      entryCount = pdoInfo.n_entries;

      for (entryLoopIndex = 0; entryLoopIndex < entryCount; entryLoopIndex++) {
        errorCode = ecrt_master_get_pdo_entry(master_,
                                              slaveIndex,
                                              syncManLoopIndex,
                                              pdoLoopIndex,
                                              entryLoopIndex,
                                              &pdoEntryInfo);

        if (errorCode) {
          ecmcRtLoggerLogError(
            "%s/%s:%d: ERROR: Function ecrt_master_get_pdo_entry() failed with error code 0x%x.\n",
            __FILE__,
            __FUNCTION__,
            __LINE__,
            errorCode);
          return 0;
        }

        printf(ECMC_IOCSH_CFG_CMD " ");
        printf(
          "\"Cfg.EcAddEntryComplete(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%d,sm%d.p%d.e%d)\"\n",
          slaveIndex,
          slaveInfo.vendor_id,
          slaveInfo.product_code,
          syncInfo.dir,
          syncManLoopIndex,
          pdoInfo.index,
          pdoEntryInfo.index,
          pdoEntryInfo.subindex,
          pdoEntryInfo.bit_length,
          syncManLoopIndex,
          pdoLoopIndex,
          entryLoopIndex);
      }
    }
    printf("#############################################\n");
  }
  return 0;
}

int ecmcEc::validate() {
  int errorCode = 0;

  // All real slaves
  for (int i = 0; i < slaveCounter_; i++) {
    if (slaveArray_[i]) {
      errorCode = slaveArray_[i]->validate();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  // Simulation slave
  if (simSlave_) {
    errorCode = simSlave_->validate();

    if (errorCode) {
      return errorCode;
    }
  }

  // Mem maps
  for (int i = 0; i < ecMemMapArrayCounter_; i++) {
    if (ecMemMapArray_[i]) {
      errorCode = ecMemMapArray_[i]->validate();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  return 0;
}

int ecmcEc::verifySlave(uint16_t alias,  /**< Slave alias. */
                        uint16_t slavePos,   /**< Slave position. */
                        uint32_t vendorId,   /**< Expected vendor ID. */
                        uint32_t productCode,  /**< Expected product code. */
                        uint32_t revisionNum /**< Revision number*/) {
  ecmcEcSlaveVerifyProduct product;
  product.productCode          = productCode;
  product.revisionNum          = revisionNum;
  product.revisionCheckEnabled = revisionNum > 0;

  return verifySlave(alias, slavePos, vendorId, &product, 1);
}

int ecmcEc::verifySlave(uint16_t alias,  /**< Slave alias. */
                        uint16_t slavePos,   /**< Slave position. */
                        uint32_t vendorId,   /**< Expected vendor ID. */
                        const ecmcEcSlaveVerifyProduct *products,
                        int productCount) {
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  int slaveCount = 0;

  if (!products || (productCount <= 0)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. No valid product codes configured (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: No EtherCAT master selected (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MASTER_NULL);
    return setErrorID(ERROR_EC_MASTER_NULL);
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return setErrorID(ERROR_EC_MASTER_NULL);
  }

  // Slave loop
  slaveCount = masterInfo.slave_count;

  if (slavePos >= slaveCount) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave index out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return setErrorID(ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
  }

  errorCode = ecrt_master_get_slave(master_, slavePos, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x (ecmc error 0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode,
      ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
    return setErrorID(ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
  }

  if (slaveInfo.position != slavePos) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. Bus position %d != %d (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      slavePos,
      slaveInfo.position,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }

  if (slaveInfo.alias != alias) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. Alias %d != %d (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      alias,
      slaveInfo.alias,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }

  if (slaveInfo.vendor_id != vendorId) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. Vendor Id 0x%x != 0x%x (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      vendorId,
      slaveInfo.vendor_id,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }


  bool productMatch        = false;
  bool revisionFail        = false;
  uint32_t failedRevision  = 0;

  for (int i = 0; i < productCount; i++) {
    if (slaveInfo.product_code != products[i].productCode) {
      continue;
    }

    productMatch = true;

    if (products[i].revisionCheckEnabled &&
        (slaveInfo.revision_number < products[i].revisionNum)) {
      revisionFail   = true;
      failedRevision = products[i].revisionNum;
      continue;
    }

    return 0;
  }

  if (!productMatch) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. Product Code 0x%x not allowed, actual 0x%x (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      products[0].productCode,
      slaveInfo.product_code,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);

    for (int i = 1; i < productCount; i++) {
      ecmcRtLoggerLogError(
        "%s/%s:%d: ERROR: Additional allowed Product Code 0x%x.\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        products[i].productCode);
    }

    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }

  if (revisionFail) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Slave verification for busposition %d failed. Revision of actual slave (0x%x) must be >= revision of config (0x%x) (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      slavePos,
      slaveInfo.revision_number,
      failedRevision,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
  }

  return setErrorID(ERROR_EC_SLAVE_VERIFICATION_FAIL);
}

int ecmcEc::checkReadyForRuntime() {
  if ((slaveCounter_ == 0) || (entryCounter_ == 0)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: No valid EtherCAT configuration (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_SLAVE_VERIFICATION_FAIL);
    return setErrorID(ERROR_EC_NO_VALID_CONFIG);
  }

  return 0;
}

uint64_t ecmcEc::getTimeNs() {
  struct timespec timeRel, timeAbs;

  if (useClockRealtime_) {
    clock_gettime(CLOCK_REALTIME, &timeAbs);
  } else {
    clock_gettime(CLOCK_MONOTONIC, &timeRel);
    timeAbs = timespecAdd(timeRel, timeOffset_);
  }

  return TIMESPEC2NS(timeAbs);
}

uint64_t ecmcEc::getTimeNs(int clock_id) {

  struct timespec timeVal;

  int ret = clock_gettime(clock_id, &timeVal);
  if(ret == -1) {
    // invalid clock index
    return 0;
  }

  return TIMESPEC2NS(timeVal);
}

uint64_t ecmcEc::getTimeOffsetNs() {
  if (useClockRealtime_) {
   return 0;
  }
  return TIMESPEC2NS(timeOffset_);
}

uint64_t ecmcEc::getLastReceiveTimeNs() {
  return lastReceiveTimeNs_;
}

uint64_t ecmcEc::getLastSendTimeNs() {
  return lastSendTimeNs_;
}

const ecmcEcCycleTiming& ecmcEc::getCycleTiming() const {
  return cycleTiming_;
}

uint32_t ecmcEc::getSlaveVendorId(uint16_t alias,  /**< Slave alias. */
                                  uint16_t slavePos /**< Slave position. */) {
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  int slaveCount = 0;

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: No EtherCAT master selected (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MASTER_NULL);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  slaveCount = masterInfo.slave_count;

  if (slavePos >= slaveCount) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave index out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return 0;
  }

  errorCode = ecrt_master_get_slave(master_, slavePos, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x (ecmc error 0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode,
      ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
    return 0;
  }

  return slaveInfo.vendor_id;
}

uint32_t ecmcEc::getSlaveProductCode(uint16_t alias,  /**< Slave alias. */
                                     uint16_t slavePos /**< Slave position. */)
{
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  int slaveCount = 0;

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: No EtherCAT master selected (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MASTER_NULL);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  slaveCount = masterInfo.slave_count;

  if (slavePos >= slaveCount) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave index out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return 0;
  }

  errorCode = ecrt_master_get_slave(master_, slavePos, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x (ecmc error 0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode,
      ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
    return 0;
  }

  return slaveInfo.product_code;
}

uint32_t ecmcEc::getSlaveRevisionNum(uint16_t alias,  /**< Slave alias. */
                                     uint16_t slavePos /**< Slave position. */)
{
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  int slaveCount = 0;

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: No EtherCAT master selected (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MASTER_NULL);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  slaveCount = masterInfo.slave_count;

  if (slavePos >= slaveCount) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave index out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return 0;
  }

  errorCode = ecrt_master_get_slave(master_, slavePos, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x (ecmc error 0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode,
      ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
    return 0;
  }

  return slaveInfo.revision_number;
}

uint32_t ecmcEc::getSlaveSerialNum(uint16_t alias,  /**< Slave alias. */
                                   uint16_t slavePos /**< Slave position. */) {
  ec_master_info_t masterInfo;
  ec_slave_info_t  slaveInfo;
  int slaveCount = 0;

  if (!master_) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: No EtherCAT master selected (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MASTER_NULL);
    return 0;
  }

  int errorCode = ecrt_master(master_, &masterInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master() failed with error code 0x%x.\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode);
    return 0;
  }

  slaveCount = masterInfo.slave_count;

  if (slavePos >= slaveCount) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave index out of range (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_INVALID_SLAVE_INDEX);
    return 0;
  }

  errorCode = ecrt_master_get_slave(master_, slavePos, &slaveInfo);

  if (errorCode) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Function ecrt_master_get_slave() failed with error code 0x%x (ecmc error 0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      errorCode,
      ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED);
    return 0;
  }

  return slaveInfo.serial_number;
}

int ecmcEc::getSlaveSdoReadSupport(uint16_t alias,
                                   uint16_t slavePos,
                                   uint32_t *result) {
  (void)alias; // Ring-position lookup matches the existing slave-info getters.
  if (!result) return ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED;
  *result = 0;
  if (!master_) return ERROR_EC_MASTER_NULL;

  ec_master_info_t masterInfo;
  if (ecrt_master(master_, &masterInfo))
    return ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED;
  if (slavePos >= masterInfo.slave_count)
    return ERROR_EC_MAIN_INVALID_SLAVE_INDEX;

  ec_slave_info_t slaveInfo;
  if (ecrt_master_get_slave(master_, slavePos, &slaveInfo))
    return ERROR_EC_MAIN_GET_SLAVE_INFO_FAILED;
  *result = slaveInfo.sdo_count > 0 ? 1u : 0u;
  return 0;
}

int ecmcEc::useClockRealtime(bool useClkRT) {
  useClockRealtime_ = useClkRT;
  return 0;
}

bool ecmcEc::getScanBusyNotRT() {
  if (!master_) {
    return false;
  }

  // typedef struct {
  //   unsigned int slave_count; /**< Number of slaves in the bus. */
  //   unsigned int link_up : 1; /**< \a true, if the network link is up. */
  //   uint8_t scan_busy; /**< \a true, while the master is scanning the bus */
  //   uint64_t app_time; /**< Application time. */
  // } ec_master_info_t;

  ec_master_info_t mInfo;
  ecrt_master(master_, &mInfo);

  return mInfo.scan_busy;
}

int ecmcEc::setEcOkDelayCycles(int cycles) {
  delayEcOKCycles_ = cycles;
  return 0;
}

int ecmcEc::addSDOAsync(uint16_t       slaveBusPosition,
                        uint16_t       index,
                        uint8_t        subIndex,
                        ecmcEcDataType dt,
                        std::string    idString,
                        size_t         arrayBytes) {
  ecmcEcSlave *slave = findSlave(slaveBusPosition);

  if (!slave) {
    ecmcRtLoggerLogError("%s/%s:%d: ERROR: Slave object is NULL (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ERROR_EC_MAIN_SLAVE_NULL);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_SLAVE_NULL);
  }

  return slave->addSDOAsync(index, /**< SDO index. */
                            subIndex, /**< SDO subindex. */
                            dt,
                            idString, arrayBytes);
}

int ecmcEc::addDomain(int exeCycles, int offsetCycles) {
  try {
    ecmcEcDomain *domain = new ecmcEcDomain(asynPortDriver_,
                                            master_,
                                            masterIndex_,
                                            domainCounter_,
                                            exeCycles,
                                            offsetCycles);
    int errorCode = domain->getErrorID();
    if (errorCode) {
      ecmcRtLoggerLogError("%s/%s:%d: ERROR: Domain[%d]: Creation failed: %s (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             domainCounter_,
             ecmcError::convertErrorIdToString(errorCode),
             errorCode);
      delete domain;
      return setErrorID(__FILE__, __FUNCTION__, __LINE__, errorCode);
    }
    domains_.push_back(domain);
    domainCounter_++;

    // Always use the latest domain for cfgs
    currentDomain_ = domain;
    currentDomain_->setFailedCyclesLimitInterlock(domainFailCyclesLimit_);
  }
  catch (std::exception& e) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to create domain object (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
  }
  return 0;
}

int ecmcEc::setDomAllowOffline(int allow) {
  if (!currentDomain_) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to create domain object (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
  }


  return currentDomain_->setAllowOffline(allow);
}

int ecmcEc::getDomAllowOffline(int *allow) {
  if (!currentDomain_) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Failed to create domain object (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
    return setErrorID(__FILE__,
                      __FUNCTION__,
                      __LINE__,
                      ERROR_EC_MAIN_CREATE_DOMAIN_FAILED);
  }

  *allow = currentDomain_->getAllowOffline();
  return 0;
}

int ecmcEc::setEcAllowOffline(int allow) {
  allowOffline_ = allow;
  return 0;
}

int ecmcEc::getEcAllowOffline() {
  return allowOffline_;
}

int ecmcEc::getDomState(int domId) {
  if (domId >= domainCounter_) {
    return -ERROR_EC_MAIN_DOMAIN_NULL;
  }

  if (!domains_[domId]) {
    return -ERROR_EC_MAIN_DOMAIN_NULL;
  }

  // just use getOK, because state is checke cyclically with other function
  return domains_[domId]->getOK();
}

int ecmcEc::addSimEntry(int            position,     // Slave position.
                        std::string    id,
                        ecmcEcDataType dt,
                        uint64_t value) {

  // Ensure master can support datatype
  if (!validEntryType(dt)) {
    ecmcRtLoggerLogError(
      "%s/%s:%d: ERROR: Data type is not supported for current installed master. Please upgrade to newer ethercat master version (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_EC_DATATYPE_NOT_VALID);
    return setErrorID(__FILE__, __FUNCTION__, __LINE__,
                      ERROR_EC_DATATYPE_NOT_VALID);
  }

  ecmcEcSlave *slave = findSlave(position);

  if (slave == NULL) {
    return ERROR_EC_MAIN_SLAVE_NULL;
  }

  int errorCode = slave->addSimEntry(id,
                                     dt,
                                     value);

  if (errorCode) {
    return errorCode;
  }
  entryCounter_++;

  ecAsynParams_[ECMC_ASYN_EC_PAR_ENTRY_COUNT_ID]->refreshParam(1);
  asynPortDriver_->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                      ECMC_ASYN_DEFAULT_ADDR);

  return 0;
}

int ecmcEc::configureSdoQueue(int slaveId, const char *name, int writeOnValue,
                              int preopOnly) {
  if (!name || (writeOnValue!=0 && writeOnValue!=1) ||
      (preopOnly!=0 && preopOnly!=1) || sdoQueue_.running())
    return ERROR_EC_SDO_ASYNC_VALUE;
  auto *slave=findSlave(slaveId);
  if (!slave) return ERROR_MAIN_EC_SLAVE_NULL;
  int index=-1;
  int error=slave->findSDOAsyncIndex(name,&index);
  if (error) return error;
  auto *sdo=slave->getSDOAsync(index);
  const bool alreadyQueued=sdo->queued();
  error=sdo->configureQueue(&sdoQueue_,writeOnValue!=0,preopOnly!=0);
  if (!error && !alreadyQueued) queuedSdos_.push_back(sdo);
  return error;
}

void ecmcEc::reportStartupSdoStatus() const {
  ecmcRtLoggerLogError("Startup SDO status: remaining=%zu, verification error=0x%x.\n",
                        sdoQueue_.startupRemaining(),sdoQueue_.startupError());
  for (const auto *sdo : queuedSdos_) {
    if (sdo->getBusy() || sdo->getSdoError() || !sdo->startupWriteVerified())
      ecmcRtLoggerLogError("Startup SDO: slave=%d, name=%s, slave OP=%d, busy=%d, error=0x%x.\n",
        sdo->getSlavePosition(),sdo->getName().c_str(),sdo->queuedTransferReady(),
        sdo->getBusy(),sdo->getSdoError());
  }
}

int ecmcEc::startupSdoError() const {
  for (auto *sdo : queuedSdos_) {
    if (sdo->getSdoError()) return sdo->getSdoError();
    if (!sdo->startupWriteVerified()) return ERROR_EC_SDO_VERIFY;
  }
  return 0;
}

int ecmcEc::validateStartupSdo(const ecmcEcAsyncSDO *sdo) {
  if (!sdo) return ERROR_EC_SDO_ASYNC_NOT_FOUND;
  auto *slave=findSlave(sdo->getSlavePosition());
  const uint16_t index=sdo->getIndex();
  if (!slave ||
      (index>=0x1600 && index<=0x1bff) || (index>=0x1c10 && index<=0x1c2f))
    return ERROR_EC_SDO_CONFIG_CONFLICT;
  return 0;
}
