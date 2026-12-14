/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcMainThread.cpp
*
*  Created on: Jan 11, 2019
*      Author: anderssandstrom
*
\*************************************************************************/

#define __STDC_FORMAT_MACROS  // for printf uint_64_t
#include <inttypes.h>
#include <stdlib.h>
#include <math.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <time.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sched.h>
#include <pthread.h>
#include <exception>
#include <algorithm>
#include <atomic>
#include <string>

#include "epicsThread.h"
#include "ecmcMainThread.h"
#include "ecmcGeneral.h"
#include "ecrt.h"
#include "ecmcDefinitions.h"
#include "ecmcErrorsList.h"
#include "ecmcSdoErrors.h"
#include "ecmcGlobals.h"
#include "ecmcOctetIF.h"
#include "ecmcEthercat.h"
#include "ecmcEthercatDriver.h"
#include "ecmcIoConfig.h"
#include "ecmcMotion.h"
#include "ecmcRtLogger.h"
#include "ecmcRtLoggerPortDriver.h"
#include "ecmcPLC.h"
#include "ecmcMisc.h"
#include "ecmcAsynPortDriver.h"
#include "ecmcMotorRecordController.h"
#include "ecmcCom.h"
#include "ecmcMotionSequence.h"
#include "ecmcFastSamplerService.h"
#include "ecmcThreadTiming.h"
#include "ecmcAsynRefreshCycle.h"
#include "ecmcPlcDiagnostic.h"
#include "ecmcPlcProfile.h"
#include "ecmcPluginProfile.h"

/****************************************************************************/
extern int allowCallbackEpicsState;

static unsigned int counter                          = 0;
static ecmcThreadTiming::Window threadTimingWindow;
// Cyclic-thread-only marker for the cycle whose duration is read next.
static bool threadTimingCallbacks=false;
static uint32_t threadTimingScalarRefreshes=0;
static uint32_t threadTimingDispatchNs=0;
// Fixed storage, no asyn publication from this object. Admission remains
// closed until the independent sampler service is installed.

static struct timespec masterActivationTimeMonotonic = {};
static struct timespec masterActivationTimeOffset    = {};
static struct timespec masterActivationTimeRealtime  = {};
static std::atomic<int> iocExitRequested {0};
static std::atomic<int> iocExitCode {0};
static std::atomic<bool> iocRunning {false};
static std::atomic<bool> startupMotionHeld {true};
static std::atomic<bool> startupCommandsHeld {true};
static std::atomic<int> startupSharedBlockingAxis {-1};
static std::atomic<bool> startupGateConfigured {true};

void ecmcNotifyIocRunning(void) {
  iocRunning.store(true, std::memory_order_release);
}

int ecmcIocRunning(void) {
  return iocRunning.load(std::memory_order_acquire);
}

int ecmcStartupMotionHeld(void) {
  return startupMotionHeld.load(std::memory_order_acquire);
}

int ecmcStartupCommandsHeld(void) {
  return startupCommandsHeld.load(std::memory_order_acquire);
}

int ecmcStartupSharedBlockingAxis(void) {
  return startupSharedBlockingAxis.load(std::memory_order_acquire);
}

/*****************************************************************************/

static inline void setShmAccessErrorIfNeeded(int errorCode) {
  if (!shmAccessError) {
    shmAccessError = errorCode;
  }
}

static void printStartupTimeoutLogBuffers() {
  LOGERR("Printing ECMC configuration log buffer after EtherCAT startup timeout.\n");
  ecmcLogBufferPrint();
}

static inline bool writeMasterStatus(int masterId, char status) {
  if (!shmObj.valid) {
    setShmAccessErrorIfNeeded(shmInitError ? shmInitError : ERROR_SHM_NULL);
    return false;
  }

  if ((masterId >= ECMC_SHM_MAX_MASTERS) ||
      (masterId <= -ECMC_SHM_MAX_MASTERS)) {
    setShmAccessErrorIfNeeded(ERROR_SHM_INDEX_OUT_OF_RANGE);
    return false;
  }

  if (masterId >= 0) {
    shmObj.mstPtr[masterId] = status;
  } else {
    shmObj.simMstPtr[-masterId + ECMC_SHM_MAX_MASTERS] = status;
  }

  return true;
}

void printStatus() {
  // Print axis diagnostics to screen
  if (PRINT_STDOUT_BIT12() && (axisDiagIndex < ECMC_MAX_AXES) &&
      (axisDiagIndex >= 0)) {
    if (axes[axisDiagIndex] != NULL) {
      axes[axisDiagIndex]->printAxisStatus();
    }
  }
}

void updateAsynParams(int force) {
  auto * const localAsynPort = asynPort;
  if (!localAsynPort) {
    return;
  }

  if (!localAsynPort->getAllowRtThreadCom()) {
    return;
  }

  int errorCode = 0;
  threadTimingWindow.tick(threadDiag, ecmcThreadTiming::mailbox(), force != 0);

  controllerErrorOld = controllerError;
  controllerError    = getControllerError();

  if ((controllerErrorOld != controllerError) || force) { // update on change
    controllerErrorMsg = getErrorString(controllerError);
    ecmcRtLoggerPortDriverSetMcuError(controllerError);
    errorCode          =
      mainAsynParams[ECMC_ASYN_MAIN_PAR_ERROR_ID_ID]->refreshParamRT(1);
    errorCode =
      mainAsynParams[ECMC_ASYN_MAIN_PAR_ERROR_MSG_ID]->refreshMigratedArrayRT(
        (uint8_t *)controllerErrorMsg, strlen(controllerErrorMsg));
  }

  // Asyn callbacks for all parameters (except arrays)
  if (asynSkipUpdateCounterFastest && !force) {
    asynSkipUpdateCounterFastest--;
  } else {
    asynSkipUpdateCounterFastest = localAsynPort->getFastestUpdateRate() - 1;

    if (asynSkipUpdateCounterFastest < 0) {
      asynSkipUpdateCounterFastest = 0;
    }

    if (localAsynPort->getAllowRtThreadCom()) {
      threadTimingCallbacks=true;
      if (threadTimingWindow.profile.enabled) {
        struct timespec before, after;
        clock_gettime(CLOCK_MONOTONIC,&before);
        localAsynPort->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,ECMC_ASYN_DEFAULT_ADDR);
        clock_gettime(CLOCK_MONOTONIC,&after);
        threadTimingDispatchNs=DIFF_NS(before,after);
      } else {
        localAsynPort->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,ECMC_ASYN_DEFAULT_ADDR);
      }

      /* refresh updated counter (To know in epics when refresh have been made)
      waveform*/
      ecmcUpdatedCounter++;
      mainAsynParams[ECMC_ASYN_MAIN_PAR_UPDATE_READY_ID]->refreshParamRT(1);
    }
  }
}

int requestIocExitFromRt(int exitCode) {
  iocExitCode.store(exitCode, std::memory_order_relaxed);
  iocExitRequested.store(1, std::memory_order_release);
  return 0;
}

// ****** Threading
typedef void (*rtTHREADFUNC)(void *parm);

struct rtThreadOSD {
  pthread_t      thread;
  pthread_attr_t attr;
  void          *usr;
  rtTHREADFUNC   start;
};

typedef struct rtThreadOSD *rtThreadId;

static void* start_routine(void *arg) {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  rtThreadId thread = (rtThreadId)arg;
  thread->start(thread->usr);
  return NULL;
}

rtThreadId rtThreadCreate(
  const char *name, unsigned int priority, unsigned int stackSize,
  rtTHREADFUNC funptr, void *parm) {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  struct sched_param sched = { 0 };
  rtThreadId thread        = (rtThreadId)calloc(1, sizeof(struct rtThreadOSD));
  if (!thread) {
    LOGERR("rtThreadCreate: allocation failed\n");
    return NULL;
  }
  int result = pthread_attr_init(&thread->attr);
  if (result) {
    LOGERR("rtThreadCreate: attribute initialization failed (%d)\n", result);
    free(thread);
    return NULL;
  }
  sched.sched_priority = priority;
  if (priority) {
    result = pthread_attr_setinheritsched(&thread->attr, PTHREAD_EXPLICIT_SCHED);
    if (!result) result = pthread_attr_setschedpolicy(&thread->attr, SCHED_FIFO);
    if (!result) result = pthread_attr_setschedparam(&thread->attr, &sched);
  }
  if (!result) {
    result = pthread_attr_setstacksize(&thread->attr, PTHREAD_STACK_MIN + stackSize);
  }
  if (result) {
    LOGERR("rtThreadCreate: attribute setup failed (%d)\n", result);
    pthread_attr_destroy(&thread->attr);
    free(thread);
    return NULL;
  }

  thread->start = funptr;
  thread->usr   = parm;
  result = pthread_create(&thread->thread,
                          &thread->attr,
                          start_routine,
                          thread);

  pthread_attr_destroy(&thread->attr);
  if (result == 0) {
    pthread_setname_np(thread->thread, name);
    return thread;
  } else {
    switch (result) {
    case EAGAIN: LOGERR("rtThreadCreate: EAGAIN (%d)\n", result);
      break;

    case EINVAL: LOGERR("rtThreadCreate: EINVAL (%d)\n", result);
      break;

    case EPERM: LOGERR("rtThreadCreate: EPERM (%d)\n", result);
      break;

    default:
      LOGERR("rtThreadCreate: other error %d\n", result);
      break;
    }
    free(thread);
    return NULL;
  }
}

struct timespec timespec_add(struct timespec time1, struct timespec time2) {
  struct timespec result;

  if ((time1.tv_nsec + time2.tv_nsec) >= MCU_NSEC_PER_SEC) {
    result.tv_sec  = time1.tv_sec + time2.tv_sec + 1;
    result.tv_nsec = time1.tv_nsec + time2.tv_nsec - MCU_NSEC_PER_SEC;
  } else {
    result.tv_sec  = time1.tv_sec + time2.tv_sec;
    result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
  }
  return result;
}

struct timespec timespec_sub(struct timespec time1, struct timespec time2) {
  struct timespec result;

  result.tv_sec  = time1.tv_sec - time2.tv_sec;
  result.tv_nsec = time1.tv_nsec - time2.tv_nsec;

  if ((time1.tv_nsec - time2.tv_nsec) < 0) {
    result.tv_sec  = result.tv_sec - 1;
    result.tv_nsec = result.tv_nsec + MCU_NSEC_PER_SEC;
  }
  return result;
}

namespace {
// Non-owning membership snapshot for one runtime entry. The configuration owns
// these objects; their state remains live. Preserve ascending source-index order
// and the original axis PLC IDs when compacting sparse arrays.
// Construction and all cyclic dispatch remain on the same cyclic RT thread.
struct RuntimeObjects {
  int activeAxisCount             = 0;
  ecmcAxisBase *activeAxes[ECMC_MAX_AXES] = {};
  int activeAxisPlcId[ECMC_MAX_AXES] = {};
  int activeMasterSlaveCount      = 0;
  ecmcMasterSlaveStateMachine *activeMasterSlaves[ECMC_MAX_MST_SLVS_SMS] = {};
  int activePluginCount           = 0;
  ecmcPluginLib *activePlugins[ECMC_MAX_PLUGINS] = {};
  int activePluginIds[ECMC_MAX_PLUGINS] = {};
  int activeCppLogicCount      = 0;
  ecmcCppLogicLib *activeCppLogics[ECMC_MAX_PLUGINS] = {};
  int activeMotionSeqCount = 0;
  ecmcMotionSequence *activeMotionSeqs[ECMC_MAX_MOTION_SEQUENCES] = {};

  RuntimeObjects(ecmcAxisBase *const *axisObjects,
                 ecmcMasterSlaveStateMachine *const *masterSlaveObjects,
                 ecmcPluginLib *const *pluginObjects,
                 ecmcCppLogicLib *const *cppLogicObjects,
                 ecmcMotionSequence *const *motionSequenceObjects) {
    for (int axisIndex = 0; axisIndex < ECMC_MAX_AXES; ++axisIndex) {
      auto * const axis = axisObjects[axisIndex];
      if (axis != NULL) {
        activeAxes[activeAxisCount] = axis;
        activeAxisPlcId[activeAxisCount] = AXIS_PLC_ID_TO_PLC_ID(axisIndex);
        activeAxisCount++;
      }
    }
    for (int smsIndex = 0; smsIndex < ECMC_MAX_MST_SLVS_SMS; ++smsIndex) {
      auto * const masterSlaveSM = masterSlaveObjects[smsIndex];
      if (masterSlaveSM != NULL) {
        activeMasterSlaves[activeMasterSlaveCount] = masterSlaveSM;
        activeMasterSlaveCount++;
      }
    }
    for (int pluginIndex = 0; pluginIndex < ECMC_MAX_PLUGINS; ++pluginIndex) {
      auto * const plugin = pluginObjects[pluginIndex];
      if (plugin != NULL) {
        activePlugins[activePluginCount] = plugin;
        activePluginIds[activePluginCount] = pluginIndex;
        activePluginCount++;
      }
    }
    for (int logicIndex = 0; logicIndex < ECMC_MAX_PLUGINS; ++logicIndex) {
      auto * const nativeLogic = cppLogicObjects[logicIndex];
      if (nativeLogic != NULL) {
        activeCppLogics[activeCppLogicCount] = nativeLogic;
        activeCppLogicCount++;
      }
    }
    for (int seqIndex = 0; seqIndex < ECMC_MAX_MOTION_SEQUENCES; ++seqIndex) {
      auto * const motionSeq = motionSequenceObjects[seqIndex];
      if (motionSeq != NULL) {
        activeMotionSeqs[activeMotionSeqCount] = motionSeq;
        activeMotionSeqCount++;
      }
    }
  }
};
// Mutable startup progress belongs to one cyclic RT invocation. The two
// releases are distinct: axis initialization runs before command producers.
struct StartupState {
  bool axisInitializationReleased;
  bool commandsReleased;
  bool timedOut = false;
  bool masterSlaveCommandsReleased[ECMC_MAX_MST_SLVS_SMS] = {};
  double waitSeconds = 0;
  double stableSeconds = 0;
  double motorWaitSeconds = 0;

  // Collected by the cyclic thread and logged after send, even while the main
  // diagnostic PV publication is disabled during startup. No new clock reads.
  bool timingFirstLogged = false;
  timespec timingLastStart = {};
  timespec timingFirstSend = {};
  double timingMaxWakeNs = 0, timingMaxExecutionNs = 0;
  double timingMinPeriodNs = 0, timingMaxPeriodNs = 0;
  double timingNextReportNs = 5.0e9;

  static double timingDeltaNs(const timespec &from, const timespec &to) {
    return static_cast<double>(to.tv_sec-from.tv_sec)*1.0e9 +
           static_cast<double>(to.tv_nsec-from.tv_nsec);
  }

  void recordTiming(int master, const timespec &activation,
                    const timespec &scheduled, const timespec &start,
                    const timespec &sent, const timespec &end) {
    const double wake=timingDeltaNs(scheduled,start);
    const double execution=timingDeltaNs(start,end);
    if (!timingFirstLogged) {
      timingFirstSend=sent;
      ecmcRtLoggerLogInfo("Startup timing master %d: first send %.3f ms after startup timestamp; wake latency %.3f us; execution %.3f us.\n",
        master,timingDeltaNs(activation,sent)/1.0e6,wake/1.0e3,execution/1.0e3);
      timingFirstLogged=true;
    } else {
      const double period=timingDeltaNs(timingLastStart,start);
      if (!timingMinPeriodNs || period<timingMinPeriodNs) timingMinPeriodNs=period;
      if (period>timingMaxPeriodNs) timingMaxPeriodNs=period;
    }
    timingLastStart=start;
    if (wake>timingMaxWakeNs) timingMaxWakeNs=wake;
    if (execution>timingMaxExecutionNs) timingMaxExecutionNs=execution;
    const double elapsed=timingDeltaNs(timingFirstSend,end);
    if (elapsed>=timingNextReportNs) {
      ecmcRtLoggerLogInfo("Startup timing master %d at %.1f s: max wake latency %.3f us; max execution %.3f us; cycle period min/max %.3f/%.3f us.\n",
        master,elapsed/1.0e9,timingMaxWakeNs/1.0e3,timingMaxExecutionNs/1.0e3,
        timingMinPeriodNs/1.0e3,timingMaxPeriodNs/1.0e3);
      timingNextReportNs=elapsed+5.0e9;
    }
  }

  explicit StartupState(bool gateEnabled)
    : axisInitializationReleased(!gateEnabled), commandsReleased(!gateEnabled) {}
};
}  // namespace

void cyclic_task(void *usr) {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  int i      = 0;
  int ecStat = 0;
  struct timespec wakeupTime, sendTime, lastSendTime = {};
  struct timespec startTime, endTime, lastStartTime = {};
  struct timespec offsetStartTime = {};
  const struct timespec cycletime = { 0, (long int)mcuPeriod };
  int masterId                    = ec->getMasterIndex();
  const bool hasRealMaster        = masterId >= 0;
  ecmcEthercatDriver io(*ec);
  const auto &additionalIo = ecmcAdditionalIoDrivers();
  int diagnosticsUpdateFreqHzCached = -1;
  int slowCycleInterval           = 1;

  int writeToShm = masterId < ECMC_SHM_MAX_MASTERS &&
                   masterId > -ECMC_SHM_MAX_MASTERS;

  offsetStartTime.tv_nsec = MCU_NSEC_PER_SEC / 10;
  offsetStartTime.tv_sec  = 0;

  // start 100ms + 1 period after  master activate (in setAppMode())
  wakeupTime = timespec_add(masterActivationTimeMonotonic, offsetStartTime);

  // Build membership once per RT entry; no allocations or ownership changes.
  const RuntimeObjects runtime(axes, masterSlaveSMs, plugins, cppLogics, motionSeqs);

  prepareControllerErrorObjectsRT();

  // Snapshot the configuration once per runtime entry.
  bool axisDataInputsConfigured[ECMC_MAX_AXES] = {};
  if (plcs && plcs->hasDataInputProducers()) {
    for (int i = 0; i < runtime.activeAxisCount; ++i) {
      axisDataInputsConfigured[i] = plcs->hasDataInputProducersForAxis(
          runtime.activeAxisPlcId[i] - ECMC_MAX_PLCS);
    }
  }
  const bool startupGateEnabled =
    startupGateConfigured.load(std::memory_order_acquire) || !ec->startupSdosReady();
  // Explicit opt-out for applications that never call iocInit/iocRun.
  const char *waitForIoc = getenv("ECMC_WAIT_FOR_IOC_RUNNING");
  const bool waitForIocRunning = !waitForIoc || strcmp(waitForIoc, "0") != 0;
  StartupState startup(startupGateEnabled);
  startupMotionHeld.store(startupGateEnabled, std::memory_order_release);
  for (int axisIndex = 0; axisIndex < runtime.activeAxisCount; ++axisIndex)
    runtime.activeAxes[axisIndex]->setStartupCommandsReleased(false);
  startupSharedBlockingAxis.store(-1, std::memory_order_release);
  startupCommandsHeld.store(startupGateEnabled, std::memory_order_release);
  if (startupGateEnabled) {
    ecmcRtLoggerLogInfo("Startup gate enabled: holding axes and PLCs until IOC readiness and EtherCAT stabilization.\n");
  } else {
    ecmcRtLoggerLogInfo("Startup gate disabled: using legacy axis/PLC startup.\n");
  }

  // Ownership belongs to this thread, not to the asynchronously changed mode.
  ecmcAsynPortDriver *heldAsynPort = nullptr;
  epicsMutexId heldRTMutex = nullptr;

  // The diagnostic measurement window is fixed for this runtime entry.
  const char *timingMs = getenv("ECMC_THREAD_TIMING_WINDOW_MS");
  char *timingEnd = nullptr;
  double windowMs = timingMs ? strtod(timingMs, &timingEnd) : 1000.0;
  if (!timingMs || timingEnd == timingMs || *timingEnd ||
      !isfinite(windowMs) || windowMs < 1.0 || windowMs > 3600000.0)
    windowMs = 1000.0;
  const double timingCycles = std::max(1.0, std::min(4294967295.0,
      ceil(windowMs * static_cast<double>(mcuFrequency) / 1000.0)));
  threadTimingWindow.configure(static_cast<unsigned>(timingCycles), threadDiag);
  ecmcPlcProfile::configureWindow(windowMs);
  ecmcPluginProfile::configureWindow(windowMs);
  // Initialize the mailbox before entering the cyclic loop.
  (void)ecmcThreadTiming::mailbox();

  const char *profileAsyn=getenv("ECMC_THREAD_ASYN_PROFILE");
  threadTimingWindow.profile.enabled=profileAsyn && strcmp(profileAsyn,"1")==0;
  threadTimingScalarRefreshes=threadTimingDispatchNs=0;
  ecmcThreadTiming::scalarRefreshCounter()=threadTimingWindow.profile.enabled ? &threadTimingScalarRefreshes : nullptr;
  uint64_t samplerCycle = 0;
  threadTimingCallbacks=false;
  ecmcLogBufferSetCyclicProducer(true);
  while (appModeCmd == ECMC_MODE_RUNTIME) {
    if (iocExitRequested.load(std::memory_order_acquire)) {
      appModeCmd = ECMC_MODE_CONFIG;
      break;
    }

    const bool ioActive = io.isActive();
    auto * const localAsynPort = asynPort;

    wakeupTime.tv_nsec += cycletime.tv_nsec;
    if (wakeupTime.tv_nsec >= MCU_NSEC_PER_SEC) {
      wakeupTime.tv_sec++;
      wakeupTime.tv_nsec -= MCU_NSEC_PER_SEC;
    }

    // Release in reverse acquisition order, only if we acquired the lock.
    if (heldRTMutex) {
      epicsMutexUnlock(heldRTMutex);
      heldRTMutex = nullptr;
    }
    if (heldAsynPort) {
      heldAsynPort->unlock();
      heldAsynPort = nullptr;
    }

    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeupTime, NULL);

    // Startup may still hold the asyn port while waiting for the RT thread.
    if ((appModeStat == ECMC_MODE_RUNTIME) && localAsynPort) {
      if (localAsynPort->lock() != asynSuccess) {
        ecmcRtLoggerLogError("RT thread: failed to lock asyn port; stopping runtime.\n");
        appModeCmd = ECMC_MODE_CONFIG;
        break;
      }
      heldAsynPort = localAsynPort;
    }

    // Mutex for motor record access
    if (ecmcRTMutex) {
      if (epicsMutexLock(ecmcRTMutex) != epicsMutexLockOK) {
        ecmcRtLoggerLogError("RT thread: failed to lock motor-access mutex; stopping runtime.\n");
        appModeCmd = ECMC_MODE_CONFIG;
        break;
      }
      heldRTMutex = ecmcRTMutex;
    }

    clock_gettime(CLOCK_MONOTONIC, &startTime);
    ecmcAsynRefreshCycle::reference().begin(samplerCycle);

    threadDiag.latency_ns    = DIFF_NS(wakeupTime, startTime);
    threadDiag.period_ns     = DIFF_NS(lastStartTime, startTime);
    threadDiag.exec_ns       = samplerCycle ? DIFF_NS(lastStartTime, endTime) : 0;
    threadDiag.sendperiod_ns = DIFF_NS(lastSendTime, sendTime);
    lastStartTime            = startTime;
    lastSendTime             = sendTime;

    if (threadDiag.latency_ns > threadDiag.latency_max_ns) {
      threadDiag.latency_max_ns = threadDiag.latency_ns;
    }

    if (threadDiag.latency_ns < threadDiag.latency_min_ns) {
      threadDiag.latency_min_ns = threadDiag.latency_ns;
    }

    if (threadDiag.period_ns > threadDiag.period_max_ns) {
      threadDiag.period_max_ns = threadDiag.period_ns;
    }

    if (threadDiag.period_ns < threadDiag.period_min_ns) {
      threadDiag.period_min_ns = threadDiag.period_ns;
    }

    // The first iteration has no completed preceding cycle.
    if (samplerCycle) {
      threadTimingWindow.recordExecution(threadDiag.exec_ns,threadTimingCallbacks);
      threadTimingWindow.profile.record(threadDiag.exec_ns,threadTimingScalarRefreshes,threadTimingCallbacks,threadTimingDispatchNs);
      if (threadDiag.exec_ns > threadDiag.exec_max_ns) {
        threadDiag.exec_max_ns = threadDiag.exec_ns;
      }
      if (threadDiag.exec_ns < threadDiag.exec_min_ns) {
        threadDiag.exec_min_ns = threadDiag.exec_ns;
      }
    }

    threadTimingCallbacks=false;
    threadTimingScalarRefreshes=threadTimingDispatchNs=0;

    if (threadDiag.sendperiod_ns > threadDiag.send_max_ns) {
      threadDiag.send_max_ns = threadDiag.sendperiod_ns;
    }

    if (threadDiag.sendperiod_ns < threadDiag.send_min_ns) {
      threadDiag.send_min_ns = threadDiag.sendperiod_ns;
    }

    if (ioActive) {
      io.readInputs(startTime, masterActivationTimeOffset);
      ecStat = io.updateIoStatus();
    } else {
      ecStat = 1;
    }

    bool additionalIoReady = true;
    for (auto *driver : additionalIo) {
      if (!driver->isActive()) continue;
      driver->readInputs(startTime, masterActivationTimeOffset);
      const int driverStatus = driver->updateIoStatus();
      // In masterless mode the simulation backends supply runtime bus health.
      // Preserve physical EtherCAT health semantics in mixed configurations.
      if (!hasRealMaster && !driverStatus) ecStat = 0;
      additionalIoReady &= driver->timingReady();
    }

    // Master to master coms
    if (writeToShm) {
      if (hasRealMaster) {
        writeMasterStatus(masterId, 1 + ecStat);  // ec OK
      } else {   // NO ec master
        writeMasterStatus(masterId, 1);
      }
    }

    // First release axis initialization after IOC/bus readiness. Without a
    // master, ecStat is healthy and bus timing checks are skipped above/below.
    if (!startup.axisInitializationReleased && !startup.timedOut &&
        (!waitForIocRunning || iocRunning.load(std::memory_order_acquire))) {
      startup.waitSeconds += mcuPeriod / 1.0e9;
      const bool timingReady = (!ioActive || io.timingReady()) && additionalIoReady;
      if (ecStat && timingReady && ec->startupSdosReady()) {
        startup.stableSeconds += mcuPeriod / 1.0e9;
      } else {
        startup.stableSeconds = 0;
      }
      if (startup.stableSeconds >= 2.0) {
        // One reset attempt per startup, only for transient bus/axis errors.
        if (ioActive) {
          io.resetStartupErrors();
        }
        for (i = 0; i < runtime.activeAxisCount; ++i) {
          const int error = runtime.activeAxes[i]->getErrorID();
          if (error == ERROR_AXIS_HW_NOT_READY ||
              error == ERROR_AXIS_HARDWARE_STATUS_NOT_OK) {
            runtime.activeAxes[i]->errorReset();
          }
        }
        startup.axisInitializationReleased = true;
        startupMotionHeld.store(false, std::memory_order_release);
        ecmcRtLoggerLogInfo("Startup: IOC ready and EtherCAT stable for 2s; releasing axis initialization, PLCs, plugins and C++ logic.\n");
      } else if (startup.waitSeconds >= ecTimeoutSeconds) {
        startup.timedOut = true;
        ecmcRtLoggerLogError("Startup readiness: bus=%d, timing=%d, SDO=%d, stable=%.3fs, elapsed=%.3fs.\n",
                              ecStat,timingReady,ec->startupSdosReady(),
                              startup.stableSeconds,startup.waitSeconds);
        if (ioActive) ec->reportStartupBlockers(true);
        ec->reportStartupSdoStatus();
        ecmcRtLoggerLogError("Startup: EtherCAT/SDO verification did not become ready after IOC running; axes and PLCs remain held. Restart runtime after resolving the fault.\n");
      }
    }

    // Release each axis after its native/motor handshake. Masters additionally
    // wait for their own group; shared programs keep the aggregate gate.
    if (startup.axisInitializationReleased && !startup.commandsReleased) {
      startup.motorWaitSeconds += mcuPeriod / 1.0e9;
      if (startup.motorWaitSeconds >= (ecTimeoutSeconds > 0 ? ecTimeoutSeconds : 30.0)) {
        ecmcRtLoggerLogError("Startup: axis startup still pending; waiting axes and shared motion producers remain held; PLCs, plugins and C++ logic can run. See the per-axis reasons below and check the motor-controller report for motor-record startup details.\n");
        for (int axisIndex = 0; axisIndex < runtime.activeAxisCount; ++axisIndex) {
          if (runtime.activeAxes[axisIndex]->getStartupCommandsHeld()) {
            ecmcRtLoggerLogError("Startup: axis %d waiting: axis initialization pending=%d, motor-record startup pending=%d, reason=%s, blocking axis=%d, group=%d.\n",
              runtime.activeAxes[axisIndex]->getAxisID(), runtime.activeAxes[axisIndex]->getInStartupPhase(),
              !runtime.activeAxes[axisIndex]->getMotorRecordStartupReady(),
              runtime.activeAxes[axisIndex]->getStartupHoldReason(),
              runtime.activeAxes[axisIndex]->getStartupBlockingAxis(),
              runtime.activeAxes[axisIndex]->getStartupBlockingGroup());
          }
        }
        startup.motorWaitSeconds = 0;
      }

      const bool ioReady = ecStat && (!ioActive || io.timingReady()) && additionalIoReady;
      for (int group = 0; ioReady && group < runtime.activeMasterSlaveCount; ++group) {
        if (!startup.masterSlaveCommandsReleased[group])
          startup.masterSlaveCommandsReleased[group] = runtime.activeMasterSlaves[group]->getStartupReady();
      }
      bool axesReady = ioReady;
      int sharedBlockingAxis = -1;
      for (i = 0; i < runtime.activeAxisCount; ++i) {
        auto *axis = runtime.activeAxes[i];
        if (!axis->getStartupCommandsHeld()) continue;
        int blockingAxis = -1, blockingGroup = -1;
        for (int group = 0; group < runtime.activeMasterSlaveCount; ++group) {
          auto *machine = runtime.activeMasterSlaves[group];
          if (!startup.masterSlaveCommandsReleased[group] && machine->isMasterAxis(axis->getAxisID())) {
            blockingAxis = machine->getStartupBlockingAxis();
            blockingGroup = machine->getIndex();
            break;
          }
        }
        if (!ioReady)
          axis->setStartupHoldReason("waiting for I/O readiness");
        else if (axis->getInStartupPhase()) {
          const char *reason = axis->getHwNotReadyReason();
          axis->setStartupHoldReason(reason ? reason : "waiting for axis initialization", axis->getAxisID());
        } else if (!axis->getMotorRecordStartupReady())
          axis->setStartupHoldReason("waiting for motor-record startup handshake", axis->getAxisID());
        else if (blockingGroup >= 0)
          axis->setStartupHoldReason("waiting for master/slave group startup", blockingAxis, blockingGroup);
        else
          axis->setStartupCommandsReleased(true);
        const bool held = axis->getStartupCommandsHeld();
        if (ioReady && held && sharedBlockingAxis < 0) {
          sharedBlockingAxis = axis->getStartupBlockingAxis();
          if (sharedBlockingAxis < 0) sharedBlockingAxis = axis->getAxisID();
        }
        axesReady &= !held;
      }
      startupSharedBlockingAxis.store(sharedBlockingAxis, std::memory_order_release);
      if (axesReady) {
        startup.commandsReleased = true;
        startupCommandsHeld.store(false, std::memory_order_release);
        ecmcRtLoggerLogInfo("Startup: all axes and motor-record restoration complete; releasing shared motion producers.\n");
      }
    }

    for (i = 0; startup.commandsReleased && i < runtime.activeMotionSeqCount; i++) {
      runtime.activeMotionSeqs[i]->executeRT(mcuPeriod / 1.0e9);
    }

    const unsigned int globalMotionCommands =
      ecmcTakeGlobalMotionCommands();
    const bool stopAllAxes =
      globalMotionCommands & (ECMC_GLOBAL_CMD_STOP_ALL_AXES |
                              ECMC_GLOBAL_CMD_DISABLE_ALL_AXES);
    const bool disableAllAxes =
      globalMotionCommands & ECMC_GLOBAL_CMD_DISABLE_ALL_AXES;

    // Apply the pending global stop/disable before executing the axes.
    if (stopAllAxes) {
      for (i = 0; i < runtime.activeAxisCount; i++) {
        runtime.activeAxes[i]->stopMotion(disableAllAxes);
      }
    }

    if (plcs) plcs->plcWriteMailbox.apply();

    // Motion
    // Keep each axis PLC immediately before its axis; moving all PLCs together
    // would change which commands and feedback are visible in this cycle.
    for (i = 0; i < runtime.activeAxisCount; i++) {
      auto * const axis = runtime.activeAxes[i];
      // PLCs may establish feedback, limits or reset faults needed for axis
      // initialization. Keep motion guards independent of PLC dispatch.
      if (startup.axisInitializationReleased && plcs &&
          plcs->hasPLC(runtime.activeAxisPlcId[i])) {
        plcs->execute(runtime.activeAxisPlcId[i], ecStat);
      }
      if (axisDataInputsConfigured[i]) {
        plcs->updateDataInputHealth(runtime.activeAxisPlcId[i] - ECMC_MAX_PLCS);
      }
      axis->execute(ecStat);
    }

    // PVT motion
    if(startup.commandsReleased && pvtCtrl_) {
      pvtCtrl_->execute();
    }

    // Master Slave statemachines
    for (int i = 0; i < runtime.activeMasterSlaveCount; i++) {
      if (startup.commandsReleased || startup.masterSlaveCommandsReleased[i])
        runtime.activeMasterSlaves[i]->execute();
    }

    // Plugins
    for (i = 0; startup.axisInitializationReleased && i < runtime.activePluginCount; i++) {
      const int id=runtime.activePluginIds[i];
      const unsigned profile=ecmcPluginProfile::command(id);
      if (profile&1u) {
        const auto start=ecmcPluginProfile::Clock::now();
        pluginsError=runtime.activePlugins[i]->exeRTFunc(controllerError);
        const auto end=ecmcPluginProfile::Clock::now();
        ecmcPluginProfile::record(id,profile,start,end);
      } else {
        pluginsError=runtime.activePlugins[i]->exeRTFunc(controllerError);
      }
    }

    for (i = 0; startup.axisInitializationReleased && i < runtime.activeCppLogicCount; i++) {
      cppLogicError = runtime.activeCppLogics[i]->exeRTFunc(controllerError);
    }

    if (iocExitRequested.load(std::memory_order_acquire)) {
      appModeCmd = ECMC_MODE_CONFIG;
    }

    // General PLCs can also resolve faults in axes still waiting for startup.
    if (startup.axisInitializationReleased && plcs) {
      plcs->execute(ecStat);
    }

    // Enforce the global command after normal command producers as well.
    // Keep this second pass: PLCs/plugins may have issued new motion commands.
    if (stopAllAxes) {
      for (i = 0; i < runtime.activeAxisCount; i++) {
        runtime.activeAxes[i]->stopMotion(disableAllAxes);
      }
    }

    if (counter) {
      counter--;
    } else {    // Lower freq
      if (diagnosticsUpdateFreqHz > 0) {
        if (diagnosticsUpdateFreqHz != diagnosticsUpdateFreqHzCached) {
          slowCycleInterval = mcuFrequency / diagnosticsUpdateFreqHz;
          if (slowCycleInterval < 1) {
            slowCycleInterval = 1;
          }
          diagnosticsUpdateFreqHzCached = diagnosticsUpdateFreqHz;
        }
        counter = slowCycleInterval;

        if (ioActive) {
          io.updateDiagnostics();
        }
        printStatus();

        for (int i = 0; i < runtime.activeAxisCount; i++) {
          runtime.activeAxes[i]->slowExecute();
        }

        if (ioActive) {
          io.slowExecute();
        }
        for (auto *driver : additionalIo)
          if (driver->isActive()) driver->slowExecute();
      }
    }

    // Special safety plugin executes after ordinary producers and slow work,
    // including during startup hold, before publication and EtherCAT send.
    if (safetyplugin != NULL) {
      const unsigned profile=ecmcPluginProfile::command(ecmcPluginProfile::safetyId);
      if(profile&1u) {
        const auto start=ecmcPluginProfile::Clock::now();
        safetypluginError = safetyplugin->exeRTFunc(controllerError);
        const auto end=ecmcPluginProfile::Clock::now();
        ecmcPluginProfile::record(ecmcPluginProfile::safetyId,profile,start,end);
      } else {
        safetypluginError = safetyplugin->exeRTFunc(controllerError);
      }
    }

    ecmcPlcDiagnostic::tickRT();
    ecmcSampler.tick(samplerCycle++);

    if (localAsynPort && localAsynPort->getEpicsState() >= 14) {
      updateAsynParams(0);
    }

    clock_gettime(CLOCK_MONOTONIC, &sendTime);

    if (ioActive) {
      io.writeOutputs(masterActivationTimeOffset);
    } else if (!hasRealMaster) {
      // Preserve PLC timing without EtherCAT transport in masterless mode.
      io.setTimeOffset(masterActivationTimeOffset);
    }
    for (auto *driver : additionalIo)
      if (driver->isActive()) driver->writeOutputs(masterActivationTimeOffset);
    clock_gettime(CLOCK_MONOTONIC, &endTime);
    if (!startup.timingFirstLogged ||
        (!startup.axisInitializationReleased && !startup.timedOut)) {
      startup.recordTiming(masterId,masterActivationTimeMonotonic,wakeupTime,
                            startTime,sendTime,endTime);
    }
  }  // enc of RT-loop

  ecmcAsynRefreshCycle::reference().active=false;
  ecmcThreadTiming::scalarRefreshCounter()=nullptr;
  ecmcSampler.exit();
  ecmcLogBufferSetCyclicProducer(false);
  clearControllerErrorObjectsRT();

  // Normal configuration transitions and IOC-exit requests both release locks.
  if (heldRTMutex) {
    epicsMutexUnlock(heldRTMutex);
  }
  if (heldAsynPort) {
    heldAsynPort->unlock();
  }

  // The cyclic loop has ended and all RT locks have been released. Close
  // sampler admission and finish any non-RT source lookup before allowing
  // configuration commands to invalidate the runtime source objects.
  if (plcs) plcs->plcWriteMailbox.close();
  ecmcRtLoggerPortDriverSetPlcWriteEnabled(false);
  ecmcFastSamplerRuntimeClose();
  appModeStat = ECMC_MODE_CONFIG;

  // Write to SHM the this ioc closes down
  if (writeToShm) {
    writeMasterStatus(masterId, 0);
  }

  if (iocExitRequested.load(std::memory_order_acquire)) {
    ecmcCleanup(iocExitCode.load(std::memory_order_relaxed));
  }
}

/****************************************************************************/

// Main functions

int ecmcInitThread(void) {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  LOGINFO("\nECMC Initializes.............\n");
  LOGINFO("ESS Open Source EtherCAT Motion Control Epics Module");
  LOGINFO("\nMode: Configuration\n");

  appModeStat   = ECMC_MODE_CONFIG;
  appModeCmd    = ECMC_MODE_CONFIG;
  appModeCmdOld = appModeCmd;

  axisDiagIndex = 0;
  diagnosticsUpdateFreqHz = 10;
  setDiagAxisEnable(0);
  cppLogicError = 0;

  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    axisGroups[i] = NULL;
    axes[i] = NULL;
  }

  for (int i = 0; i < ECMC_MAX_DATA_STORAGE_OBJECTS; i++) {
    dataStorages[i] = NULL;
  }

  for (int i = 0; i < ECMC_MAX_PLUGINS; i++) {
    plugins[i] = NULL;
    cppLogics[i] = NULL;
  }

  for (int i = 0; i < ECMC_MAX_LUTS; i++) {
    luts[i] = NULL;
  }

  for (int i = 0; i < ECMC_MAX_MST_SLVS_SMS; i++) {
    masterSlaveSMs[i] = NULL;
  }

  safetyplugin = NULL;

  // Create SHM for master 2 master communication
  memset(&shmObj, 0, sizeof(ecmcShm));
  shmInitError   = createShm();
  shmAccessError = 0;

  if (shmInitError) {
    LOGWARNING("WARNING: Shared memory unavailable at startup (0x%x).\n",
           shmInitError);
  }

  plcs = NULL;

  return 0;
}

int waitForEcMasterScan(int timeoutSeconds) {
  struct timespec timeToPause;

  timeToPause.tv_sec  = 1;
  timeToPause.tv_nsec = 0;

  for (int i = 0; i < timeoutSeconds; i++) {
    clock_nanosleep(CLOCK_MONOTONIC, 0, &timeToPause, NULL);

    if (!ec->getScanBusyNotRT()) {
      LOGINFO("EtherCAT bus ready (not scanning).\n");
      ec->warnEcPortWiring();
      return 0;
    } else {
      LOGINFO("Waiting for master to complete scan of slaves.\n");
    }
  }
  LOGERR("Timeout error: EtherCAT bus not ready with scan in %d s.\n",
         timeoutSeconds);
  ec->reportStartupBlockers();
  printStartupTimeoutLogBuffers();
  setAppMode(0);
  return ERROR_MAIN_EC_SCAN_TIMEOUT;
}

int waitForThreadToStart(int timeoutSeconds) {
  struct timespec timeToPause;

  timeToPause.tv_sec  = 1;
  timeToPause.tv_nsec = 0;

  if (ec->getInitDone()) {
    LOGINFO("Starting up EtherCAT bus. Max wait time %d second(s).\n",
            timeoutSeconds);
  } else {
    LOGINFO("Starting up Realtime thread without EtherCAT support.\n");
  }

  // Startup progress is always visible, independent of the asyn trace mask.
  // This wait runs on the calling configuration thread, outside the RT loop.
  for (int i = 0; i < timeoutSeconds; i++) {
    if (ec->getInitDone()) {
      printf("Waiting for EtherCAT bus startup (%d/%d s).\n",
              i + 1,
              timeoutSeconds);
    } else {
      printf("Waiting for realtime thread startup (%d/%d s).\n",
              i + 1,
              timeoutSeconds);
    }
    clock_nanosleep(CLOCK_MONOTONIC, 0, &timeToPause, NULL);

    if (!ec->getInitDone()) {
      return 0;
    }

    if (ec->statusOK() && ec->timingStartupReady()) {
      LOGINFO("EtherCAT bus started; internal timing discovery complete.\n");
      return 0;
    }
  }
  LOGERR("Timeout error: EtherCAT bus/timing startup did not finish in %ds.\n",
         timeoutSeconds);
  ec->reportStartupBlockers();
  printStartupTimeoutLogBuffers();
  const bool busReady = ec->statusOK();
  const int startupError = busReady ? ERROR_MAIN_EC_TIMING_STARTUP_TIMEOUT :
    (ec->getErrorID() ? ec->getErrorID() : ERROR_EC_STATUS_NOT_OK);
  setAppMode(0);
  return startupError;
}

int lockMem(int size) {
  LOGINFO("INFO: Locking memory\n");

  // lock memory
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    LOGWARNING("WARNING: mlockall() failed (0x%x).\n", ERROR_MAIN_MLOCKALL_FAIL);

    // return ERROR_MAIN_MLOCKALL_FAIL;
  } else {
    // Memlock OK
    threadDiag.status = threadDiag.status | 0x2;
  }
  ecmcRtLoggerPortDriverSetMcuThreadStatus(threadDiag.status);
  mainAsynParams[ECMC_ASYN_MAIN_PAR_STATUS_ID]->refreshParamRT(1);

  /* Touch each page in this piece of memory to get it mapped into RAM
 to avoid swapping*/
  int   i;
  char *buffer;
  buffer = (char *)malloc(size);

  if (!buffer) {
    LOGERR("ERROR: Failed to allocate RT memory pre-touch buffer (0x%x).\n",
           ERROR_MAIN_RT_MEMORY_ALLOC_FAILED);
    return ERROR_MAIN_RT_MEMORY_ALLOC_FAILED;
  }

  for (i = 0; i < size; i += sysconf(_SC_PAGESIZE)) {
    /* Each write to this buffer will generate a pagefault.
       Once the pagefault is handled a page will be locked in
       memory and never given back to the system. */
    buffer[i] = 0;
  }
  free(buffer);

  return 0;
}

int startRTthread() {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);
  int prio = ECMC_PRIO_HIGH;

  if (epicsThreadCreate(ECMC_RT_THREAD_NAME, prio, ECMC_STACK_SIZE,
                        cyclic_task, NULL) == NULL) {
    LOGERR(
      "ERROR: Can't create high priority thread, fallback to low priority\n");
    prio              = ECMC_PRIO_LOW;
    threadDiag.status = 0;
    ecmcRtLoggerPortDriverSetMcuThreadStatus(threadDiag.status);
  mainAsynParams[ECMC_ASYN_MAIN_PAR_STATUS_ID]->refreshParamRT(1);
    if (epicsThreadCreate(ECMC_RT_THREAD_NAME, prio, ECMC_STACK_SIZE,
                          cyclic_task, NULL) == NULL) {
      LOGERR("ERROR: Failed to create cyclic task thread (0x%x).\n",
             ERROR_MAIN_RT_THREAD_CREATE_FAILED);
      return ERROR_MAIN_RT_THREAD_CREATE_FAILED;
    }
  } else {
    threadDiag.status = 1;
    ecmcRtLoggerPortDriverSetMcuThreadStatus(threadDiag.status);
  mainAsynParams[ECMC_ASYN_MAIN_PAR_STATUS_ID]->refreshParamRT(1);
    LOGINFO4("INFO:\t\tCreated high priority thread for cyclic task\n");
  }

  return lockMem(ECMC_PRE_ALLOCATION_SIZE);
}

int setAppModeCfg(int mode) {
  LOGINFO4("INFO:\t\tApplication in configuration mode.\n");
  ecmcFastSamplerRuntimeClose();
  appModeCmdOld = appModeCmd;
  appModeCmd    = (app_mode_type)mode;
  ecmcRtLoggerSetEnabled(0);
  ecmcLogBufferSetRuntimeMode(0);

  if ((appModeCmd == ECMC_MODE_CONFIG) &&
      (appModeCmdOld == ECMC_MODE_RUNTIME)) {
    for (int i = 0; i < ECMC_MAX_PLUGINS; ++i) {
      if (plugins[i]) {
        int errorCode = plugins[i]->exeExitRTFunc();

        if (errorCode) {
          return errorCode;
        }
      }
    }

    for (int i = 0; i < ECMC_MAX_PLUGINS; ++i) {
      if (cppLogics[i]) {
        int errorCode = cppLogics[i]->exeExitRTFunc();
        if (errorCode) {
          return errorCode;
        }
      }
    }

    if (safetyplugin) {
      safetyplugin->exeExitRTFunc();
    }

    cppLogicError = 0;
  }

  if (asynPort) {
    asynPort->setAllowRtThreadCom(false);
  }

  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    if (axes[i] != NULL) {
      axes[i]->setRealTimeStarted(false);
    }
  }

  // For some reason the "munlockall" results in several missed frames of other masters.
  // munlockall();

  return 0;
}

int setAppModeRun(int mode) {
  if (appModeStat == ECMC_MODE_RUNTIME) {
    return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;
  }

  // Also cover plugin/logic enter-RT initialization and runtime re-entry, before
  // the cyclic thread has started and established its own gate snapshot.
  for (int axisIndex = 0; axisIndex < ECMC_MAX_AXES; ++axisIndex)
    if (axes[axisIndex]) axes[axisIndex]->setStartupCommandsReleased(false);
  startupSharedBlockingAxis.store(-1, std::memory_order_release);
  startupCommandsHeld.store(startupGateConfigured.load(std::memory_order_acquire),
                            std::memory_order_release);

  // wait for ethercat scan (if rescan is just done)
  int errorCode = waitForEcMasterScan(
    ecTimeoutSeconds > 0 ? ecTimeoutSeconds : EC_START_TIMEOUT_S);

  if (errorCode) {
    return errorCode;
  }

  // Block rt communication during startup
  // (since sleep in waitForThreadToStart())
  asynPort->setAllowRtThreadCom(false);

  appModeCmdOld = appModeCmd;
  appModeCmd    = (app_mode_type)mode;

  appModeStat = ECMC_MODE_STARTUP;

  if (mainAsynParams[ECMC_ASYN_MAIN_PAR_APP_MODE_ID]) {
    mainAsynParams[ECMC_ASYN_MAIN_PAR_APP_MODE_ID]->refreshParam(1);
    asynPort->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                 ECMC_ASYN_DEFAULT_ADDR);
  }

  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    if (axes[i] != NULL) {
      axes[i]->setInStartupPhase(true);
    }
  }

  errorCode = validateConfig();

  if (errorCode) {
    return errorCode;
  }

  // Plugins
  for (int i = 0; i < ECMC_MAX_PLUGINS; ++i) {
    if (plugins[i]) {
      errorCode = plugins[i]->exeEnterRTFunc();

      if (errorCode) {
        return errorCode;
      }
    }
  }

  for (int i = 0; i < ECMC_MAX_PLUGINS; ++i) {
    if (cppLogics[i]) {
      errorCode = cppLogics[i]->exeEnterRTFunc();
      if (errorCode) {
        return errorCode;
      }
    }
  }

  if (safetyplugin) {
    errorCode = safetyplugin->exeEnterRTFunc();

    if (errorCode) {
      return errorCode;
    }
  }

  clock_gettime(CLOCK_MONOTONIC, &masterActivationTimeMonotonic);

  // absolute clock (epoch)
  clock_gettime(CLOCK_REALTIME,  &masterActivationTimeRealtime);

  masterActivationTimeOffset = timespec_sub(masterActivationTimeRealtime,
                                            masterActivationTimeMonotonic);

  if (ec->getInitDone()) {
    ecrt_master_application_time(ec->getMaster(),
                                 TIMESPEC2NS(masterActivationTimeRealtime));

    const int activationError = ec->activate();
    if (activationError == ERROR_EC_SDO_STARTUP_SUM_CHECK) return activationError;
    if (activationError) {
      LOGERR("ERROR:\t\tActivation of master failed.\n");
      return ERROR_MAIN_EC_ACTIVATE_FAILED;
    }
  } else {
    LOGWARNING(
      "WARNING: EtherCAT master not initialized. Starting ECMC without EtherCAT support.\n");
  }
  ecmcRtLoggerStart();
  ecmcRtLoggerSetEnabled(1);
  errorCode = startRTthread();

  if (errorCode) {
    return errorCode;
  }

  LOGINFO4("INFO:\t\tApplication in runtime mode.\n");

  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    if (axes[i] != NULL) {
      axes[i]->setRealTimeStarted(true);
    }
  }

  errorCode = waitForThreadToStart(
    ecTimeoutSeconds > 0 ? ecTimeoutSeconds : EC_START_TIMEOUT_S);

  if (errorCode) {
    return errorCode;
  }
  appModeStat = ECMC_MODE_RUNTIME;
  ecmcFastSamplerRuntimeOpen();
  if (plcs && plcs->onlinePlcWrites) plcs->plcWriteMailbox.open();
  ecmcRtLoggerPortDriverSetPlcWriteEnabled(plcs && plcs->plcWriteMailbox.isOpen());
  ecmcLogBufferSetRuntimeMode(1);

  if (asynPort) {
  asynPort->setAllowRtThreadCom(true);

    ecmcRtLoggerPortDriverSetMcuThreadStatus(threadDiag.status);
    mainAsynParams[ECMC_ASYN_MAIN_PAR_STATUS_ID]->refreshParam(1);
    asynPort->callParamCallbacks(ECMC_ASYN_DEFAULT_LIST,
                                 ECMC_ASYN_DEFAULT_ADDR);
  }

  int masterId = ec->getMasterIndex();
  writeMasterStatus(masterId, 1);

  return 0;
}

int setAppMode(int mode) {
  LOGINFO4("%s/%s:%d mode=%d\n", __FILE__, __FUNCTION__, __LINE__, mode);

  if (appModeStat == (app_mode_type)mode) {
    return 0;
  }

  switch ((app_mode_type)mode) {
  case ECMC_MODE_CONFIG:
    return setAppModeCfg(mode);

    break;

  case ECMC_MODE_RUNTIME:
    return setAppModeRun(mode);

    break;

  default:
    LOGWARNING("WARNING: Mode %d not implemented. (Config=%d, Runtime=%d).\n",
           mode,
           ECMC_MODE_CONFIG,
           ECMC_MODE_RUNTIME);
    return ERROR_MAIN_APP_MODE_NOT_SUPPORTED;

    break;
  }
  return 0;
}

int setStartupGate(int enable) {
  if (appModeStat != ECMC_MODE_CONFIG || appModeCmd != ECMC_MODE_CONFIG) {
    return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;
  }
  if (enable != 0 && enable != 1) {
    return ERROR_MAIN_ECMC_COMMAND_FORMAT_ERROR;
  }
  for (int axisIndex = 0; axisIndex < ECMC_MAX_AXES; ++axisIndex)
    if (axes[axisIndex]) axes[axisIndex]->setStartupCommandsReleased(false);
  startupSharedBlockingAxis.store(-1, std::memory_order_release);
  startupGateConfigured.store(enable != 0, std::memory_order_release);
  startupCommandsHeld.store(enable != 0, std::memory_order_release);
  return 0;
}

int setEcStartupTimeout(int timeSeconds) {
  LOGINFO4("%s/%s:%d timeSeconds=%d\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           timeSeconds);

  if (timeSeconds <= 0) {
    LOGERR("ERROR: Invalid EtherCAT timeout value %d. Must be > 0 (0x%x).",
           timeSeconds,
           ERROR_MAIN_EC_TIMEOUT_OUT_OF_RANGE);
    return ERROR_MAIN_EC_TIMEOUT_OUT_OF_RANGE;
  }

  ecTimeoutSeconds = timeSeconds;

  return 0;
}

int setSampleRate(double sampleRate) {
  LOGINFO4("%s/%s:%d sampleRate=%lf\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           sampleRate);

  if (!sampleRateChangeAllowed) {
    LOGERR(
      "%s/%s:%d: Error: Sample rate change not allowed. Change of sample rate is only allowed prior any object creation (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_MAIN_SAMPLE_RATE_CHANGE_NOT_ALLOWED);
    return ERROR_MAIN_SAMPLE_RATE_CHANGE_NOT_ALLOWED;
  }

  if (!isfinite(sampleRate) || (sampleRate < MCU_MIN_FREQUENCY) ||
      (sampleRate > MCU_MAX_FREQUENCY)) {
    LOGERR(
      "%s/%s:%d: Sample rate out of range. Allowed range  %lf.. %lfhz. Sample rate = %lfhz (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      MCU_MIN_FREQUENCY,
      MCU_MAX_FREQUENCY,
      sampleRate,
      ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE);
    return ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE;
  }

  mcuFrequency = sampleRate;
  mcuPeriod    = (MCU_NSEC_PER_SEC / mcuFrequency);

  return 0;
}

int setSamplePeriodMs(double samplePeriodMs) {
  LOGINFO4("%s/%s:%d samplePeriod=%lf\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           samplePeriodMs);

  if (!sampleRateChangeAllowed) {
    LOGERR(
      "%s/%s:%d: Error: Sample rate change not allowed. Change of sample rate is only allowed prior any object creation (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      ERROR_MAIN_SAMPLE_RATE_CHANGE_NOT_ALLOWED);
    return ERROR_MAIN_SAMPLE_RATE_CHANGE_NOT_ALLOWED;
  }

  if (!isfinite(samplePeriodMs) ||
      (samplePeriodMs < MCU_MIN_PERIOD_NS / 1e6) ||
      (samplePeriodMs > MCU_MAX_PERIOD_NS / 1e6)) {
    LOGERR(
      "%s/%s:%d: Sample period out of range. Allowed range  %lf.. %lfms. Sample period = %lfms (0x%x).\n",
      __FILE__,
      __FUNCTION__,
      __LINE__,
      MCU_MIN_PERIOD_NS / 1e6,
      MCU_MAX_PERIOD_NS / 1e6,
      samplePeriodMs,
      ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE);
    return ERROR_MAIN_SAMPLE_RATE_OUT_OF_RANGE;
  }

  mcuPeriod    = samplePeriodMs * 1e6; // ms to ns
  mcuFrequency = MCU_NSEC_PER_SEC / mcuPeriod;

  return 0;
}

int validateConfig() {
  LOGINFO4("%s/%s:%d\n", __FILE__, __FUNCTION__, __LINE__);

  int errorCode = 0;
  int axisCount = 0;

  if (ec->getInitDone()) {
    errorCode = ec->checkReadyForRuntime();

    if (errorCode) {
      return errorCode;
    }
  }

  // PLC links may be declared with motion configuration, before PLC programs
  // exist. Compile/resolve those links before validating their axis inputs.
  const bool plcInputsPending = plcs && plcs->hasPendingDataInputs();
  if (plcInputsPending) {
    errorCode = plcs->validate();
    if (errorCode) {
      LOGERR("ERROR: Validation failed on pending PLC data links with error code %x.", errorCode);
      return errorCode;
    }
  }

  for (int i = 0; i < ECMC_MAX_AXES; i++) {
    if (axes[i] != NULL) {
      axisCount++;
      errorCode = axes[i]->validate();

      if (errorCode) {
        LOGERR("ERROR: Validation failed on axis %d with error code %x.",
               i,
               errorCode);
        return errorCode;
      }
    }
  }

  for (int i = 0; i < ECMC_MAX_MST_SLVS_SMS; i++) {
    if (masterSlaveSMs[i] != NULL) {
      errorCode = masterSlaveSMs[i]->validate();

      if (errorCode) {
        LOGERR(
          "ERROR: Validation failed on master slave state machine %d with error code %x.",
          i,
          errorCode);
        return errorCode;
      }
    }
  }

  for (int i = 0; i < ECMC_MAX_MST_SLVS_SMS; i++) {
    if (masterSlaveSMs[i] == NULL) {
      continue;
    }
    for (int j = i + 1; j < ECMC_MAX_MST_SLVS_SMS; j++) {
      if (masterSlaveSMs[j] == NULL) {
        continue;
      }
      errorCode = masterSlaveSMs[i]->validateAxisOwnership(masterSlaveSMs[j]);
      if (errorCode) {
        LOGERR(
          "ERROR: Axis ownership validation failed between master slave state machines %d and %d with error code %x.",
          i,
          j,
          errorCode);
        return errorCode;
      }
    }
  }

  if (plcs && !plcInputsPending) {
    errorCode = plcs->validate();

    if (errorCode) {
      LOGERR("ERROR: Validation failed on plc object with error code %x.",
             errorCode);
      return errorCode;
    }
  }

  return ecmcValidateSimulations();
}
