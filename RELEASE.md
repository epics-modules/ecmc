Release Notes
===
# 11.2.4

Changes since 11.2.3 (release candidate).

## Realtime diagnostics and profiling

* Optional runtime classic plugin profiling by configured plugin ID. Average, maximum and count per thread timing window through `ecmcRTLog`; no plugin ABI change. Disabled by default, no clock reads when disabled. Classic plugin statistics exclude the dedicated safety plugin, which has its own optional profiling and RT logger capability advertisement.

* Publish numeric axis warning IDs and data-storage capacity on `ecmcRTLog`; retain legacy synchronous subscribers. Data storage status/full, index and waveform retain their coordinated acquisition publication path.

* Publish master/slave status words on `ecmcRTLog` when changed. Keep control/state writes and legacy raw status clients on the original asyn interface; only active legacy subscribers retain the original RT refresh path.

* Route built-in CppLogic read-only diagnostics through ecmcRTLog using fixed lock-free snapshots. Preserve existing application/control ports and plugin ABI; legacy raw diagnostic parameters are mirrored by the existing non-RT callback worker.

* PLC profiling now publishes per-window averages, maxima and scan counts instead of lifetime cumulative statistics. Reuse the thread timing window setting; retain existing PV names and units. Reset and re-enable start fresh measurement sessions. No additional clock reads, sample buffers or RT locks.

* Add the read-only IOC shell command `ecmcAsynReport` with a compact group/phase summary by default and filters for detailed parameter settings.
* Capture online PLC scalar-value pages through a bounded generic snapshot mailbox near the end of the main RT cycle. Values remain available when the PLC is disabled or execution is gated; formatting and request admission remain outside RT.

## Startup and drive robustness

* Permit external-trajectory axes to complete motor-record startup despite their persistent trajectory Busy state, including enabled-drive feedback. Ordinary motion readiness checks remain in effect.
* Expose `mc_get_startup_commands_held(axisId)` and improve diagnostics identifying encoder, encoder-power and drive readiness blockers. Position-only sequence-15 referencing is permitted during startup hold after native initialization; normal motion and enable requests remain held. Cover the motor-record sequence-25 mapping to position-only referencing and PLC command rejection during startup.
* Prioritize DS402 faults during the enable handshake and inhibit enable progression when bus communication is lost. Add differential drive regressions against the previous DS402 implementation for normal control-word sequences, brake timing and feedback, plus fault isolation and explicit restart after bus loss.
* Warn during configuration validation if hard-limit inputs share a signal, excluding constant inputs and PLC overrides.

## Simulation

* Move generated SIM record publication onto a dedicated per-master asyn port (`<ECMC_ASYN_PORT>_SIM<master-id>`) with a non-RT publisher and lock-free scalar exchange. The cyclic thread does not wait for SIM callbacks. Existing generated PV names and ordinary ECMC parameter names are retained; handwritten links to private SIM parameters must use the new port.
* Preserve the latest simulated output across blocked publisher bursts and propagate simulated bus communication loss to masterless axis execution. See [simulation I/O](documentation/simulation-io.md) for limitations and compatibility details.

## Motion lifecycle

* Add PLC function `mc_trg_sync(axisId)` to copy the actual position into the native ECMC target without executing motion, including when automatic execution on target writes is enabled. Supports idle disabled axes; rejects busy axes and external trajectory sources. Uses the primary encoder directly for internal feedback so it can follow `mc_set_act_pos` in the same PLC scan. Does not change the trajectory setpoint, command, execute bit or motor record.

* Clear the pending auto-enable/motion-start GlobalBusy flag and timer when execution is cancelled, including STOP after a slave drive fault before trajectory start. Cancel queued motion before invoking the sequencer so a sequencer error cannot bypass cleanup. Preserve trajectory-local Busy during deceleration.
* Extend the hardware-free master/slave start regression with cancellation after enable feedback, with and without an injected slave-axis error, and verify no delayed motion after error reset.

* Cancel queued auto-enable motion on repeated disable commands, axis errors, blocked/startup-held states, and error reset. Disabling auto-enable (including by setting a non-positive timeout) cancels an ordinary auto-enable request rather than suspending it for replay; independent coordinated starts remain supported. Reject a disabled-axis internal motion request when auto-enable is switched off instead of accepting an unqueued request. Preserve homing set-position exceptions and the existing execution-attempt diagnostic semantics.
* Abort all participating PVT axes in the RT controller if any enable, move-to-start or profile-start command fails; preserve the originating error and prevent successful enable feedback from overwriting failure. Use the existing abort/stop path, suppress triggers, and clear controller Busy when abort completes.
* Cancel queued coordinated master/slave group starts on disable while preserving ready MASTER operation. Extend ownership, idle-disable and delayed-feedback regressions.
* Preserve PLC Busy rejection for a halt followed by a new motion request in the same scan; test subsequent recovery and replacement motion against a reference trajectory.
* Add hardware-free lifecycle regression tests for six axis cancellation/rejection scenarios and six PVT scenarios, including simulated delayed stop feedback and successful multi-axis completion.

## Deployment and validation

* Use matching ecmccfg records for migrated diagnostics and profiling. The classic plugin ABI is unchanged. The separate safety/DAQ plugin integration suites live in ecmccfg; software regression coverage does not establish hardware qualification.
* The sampler service in this branch starts continuous block streaming; the finite capture core remains available internally, but finite capture is not selectable through the current asyn service. See [fast sampler](docs/fast-sampler.md).

# 11.2.3

Changes since 11.2.1.

## Realtime execution and asyn publication

* Reduce cyclic execution overhead by skipping inactive axis auto-enable/auto-disable state machines, absent axis PLCs, unconfigured PLC input health links and position compare, inactive encoder power handling, unconfigured encoder readiness/touch-probe reads and unused encoder output dispatch.
* Reduce cyclic execution overhead by skipping unnecessary EtherCAT slave input/output processing and empty internal data subscriber refreshes. Avoid redundant motor-record diagnostic snapshot copies and unchanged slave timing diagnostic updates. Configured cyclic PDO exchange, bus cycle frequency, distributed clock synchronization, asynchronous SDO processing and domain monitoring are unchanged.
* Fix stale EtherCAT slave status PVs by retrying publication when asyn updates are temporarily unavailable during startup.
* Share trajectory interlock summary calculations, avoid redundant modulo operations for normalized trajectory positions and encoder correction lookup, and reduce repeated scalar conversion, range and datatype dispatch in asyn data access. Keep the live RT communication gate effective during refresh.
* Resolve PLC axis subobjects only when needed and bind validated direct scalar reads (double and native integer fields) during configuration. Reduce redundant lookup on PLC axis writes while retaining the existing PLC variable interface.
* Configure periodic axis and EtherCAT slave scalar publication staggering at IOC startup. Matching ECMCCFG defaults `ASYN_STAGGER` to `off` when neither it nor `ECMC_ASYN_STAGGER` is set. Select `balanced` for workload-aware phase assignment or `id-based` for phases derived from axis and slave IDs. `legacy` remains an alias for `id-based`.
* ECMCCFG passes the selected mode to ECMC through `ECMC_ASYN_STAGGER`. When starting ECMC without ECMCCFG, set that variable before `iocInit` to select the mode. ECMC falls back to the experimental staggering switches when the unified setting is unset, and to `balanced` when all staggering settings are unset.
* Balanced mode assigns phases using scalar workload and sampling periods. It anchors phases to the common cycle counter and preserves them across forced refreshes. Parameters on the same axis with the same sampling period share a publication phase. Configured sampling intervals, cycle-rate publication and cyclic asyn callback dispatch are preserved.
* Add optional startup-only explicit asyn publication groups for axes and EtherCAT slaves. Objects assigned the same non-negative group ID share a publication phase for each common sampling period; different periods retain their own cadence. Group `-1` (default) preserves independent object balancing. Sparse group IDs are supported; no runtime group reconfiguration or additional cyclic scheduling work is required. Matching ECMCCFG supplies `ASYN_GROUP` configuration.
* Report the applied startup mode as `asyn_stagger_applied` in `ecmcReport(0)`. Matching ECMCCFG validates the configured mode during finalization and exposes it separately through the static `MCU-AsynMode` PV.
* Show the configured `asyn_group` and assigned `asyn_phase_offset_cycles` for axis and slave parameters in `ecmcReport(1)` and `ecmcGrepParam`. An offset of `null` means no offset is recorded. Add the non-RT ASCII query `GetAsynGroup(axN)` / `GetAsynGroup(ecM.sN)` for clients and diagnostic readbacks; reject malformed object paths.

## Diagnostics

* Move thread timing publication from the main asyn port to the RT logger and add mean cyclic execution time alongside min/max latency, period, execution and send timing.
* Add optional RT profiling for cycles with/without scalar refresh work, asyn dispatch duration, scalar counts and workload bands (0–9, 10–19, 20–49, 50–79 and 80+). Add optional PLC phase timing for separating PLC execution costs from other cyclic work.
* Publish MCU diagnostic waveform/thread status and configured PLC scan intervals through the RT logger. Retain live data access while avoiding unused legacy waveform dispatch.
* Support non-RT publication of cumulative EtherCAT domain failure counters; initialize the diagnostic port before domain registration. Preserve the underlying domain-health accounting and keep the counter implementation out of the public logger header.
* Deploy with matching ECMCCFG records: migrated diagnostics no longer use the legacy main-port thread timing publication. Existing EPICS PV names are maintained by the corresponding configuration; applications binding directly to asyn parameters must use the appropriate port.

## Fast sampler

* Introduce continuous block streaming on the dedicated `ecmcSampler` port, retaining the source selection and internal finite capture core. The current asyn service starts streaming rather than exposing a selectable finite capture mode.
* Use preallocated single-producer block storage and validated source bindings; publish immutable blocks from a paced non-RT worker, with sequence, first-cycle, dropped-block, session and actual rate diagnostics. Start the publisher lazily and join it on IOC exit.
* Allow configurable cycle divisor and publication rate (default 20 Hz). Add optional self-describing frames carrying block metadata with the samples without additional data waveform callbacks in frame mode.
* Keep acquisition at the configured RT sampling point and waveform publication outside the cyclic thread. Exercise buffer ownership, overflow/reset, cadence, start/stop and runtime admission in regression tests.

## Online PLC variable writes

* Add opt-in one-shot writes to validated writable PLC scalar variables via a lock-free mailbox. Resolve targets outside RT and consume accepted requests at the runtime boundary; reject invalid targets, duplicate/pending requests and requests outside the allowed lifecycle. Cancel outstanding requests when runtime admission is withdrawn.
* Add ASCII commands for configuring online writes, submitting a request and checking its token/status:
  ```
  Cfg.SetOnlinePlcWrites(<enable>)
  WritePLCVarOnce(<plc_index>,<variable>,<value>,<token>)
  GetPLCWriteToken()
  GetPLCWriteStatus(<token>)
  ```
* Keep runtime writes disabled unless explicitly enabled; distinguish admission and target validation failures. Preserve existing configuration-time PLC writes. Matching ECMCCFG exposes the opt-in EPICS write interface.
* Require configuration-mode opt-in (`Cfg.SetOnlinePlcWrites(1)`, or `PLC_WRITE=1` in matching ECMCCFG); the default is disabled. Permission cannot be changed while ECMC is in runtime. Existing explicitly configured PLC variable PVs are unaffected by this one-shot mailbox gate.
* Expose the actual IOC-wide mailbox admission state as read-only `RTLOG_PLC_WRITE_ENABLED` (Int32, address 0, `ecmcRTLog`), published on change outside the cyclic thread. Matching ECMCCFG provides `MCU-PlcWriteEna-RB` (0 = disabled, 1 = enabled), allowing commissioning clients to distinguish configured permission from runtime admission. An enabled mailbox does not guarantee acceptance of an individual request.

## PVT profile lifecycle and validation

* Invalidate the controller's previously built profile when position arrays are rewritten and propagate axis define failures to the caller.
* Validate requested point count against driver storage and available time samples before building; reject fewer than two points. Publish terminal BuildState/BuildStatus failure on time validation or axis-build failure instead of leaving the controller Busy. Failed rebuilds cannot execute the previously prepared profile.
* Clear controller and axis profile-in-progress flags before publishing successful Execute completion, allowing an immediate next build without waiting for another motor poll. Require an idle, non-busy PVT controller before reporting success and avoid redundant idle flag clearing.
* The controller allocation (`PVT-MaxSize`) can exceed the EPICS trajectory waveform capacity because it also accommodates readback and pulse storage. Respect the configured position/time waveform capacities when submitting a profile.

## Regression tests and performance validation

* Add a comparative offline ten-axis motion benchmark and a CI RT benchmark workflow. Extend baseline motion traces and callback-equivalence tests.
* Add hardware-free regression coverage for inactive dispatch paths, EtherCAT health/timing, encoder correction and output dispatch, trajectory normalization/interlock equivalence, asyn conversion and refresh cadence/balancing, PLC scalar access and mailbox lifecycle, RT logger transport and sampler streaming.
* Extend publication balancing regressions for explicit groups, sparse IDs, mixed sampling periods, unchanged default scheduling and diagnostic object-path parsing.
* Make the hardware-free runner report skipped scripts separately and enforce zero skips with `--strict` in GCC and Clang CI. Run the motor fault-reset/completion regression against the existing pinned ESS motor checkout via `ECMC_TEST_MOTOR_SOURCE`, retaining local `MOTOR_SOURCE` compatibility. Restrict standalone axis diagnostic text test extraction to the two required setters so unrelated RT logger additions do not enter its harness. No external motor source changes.
* Matching ECMCCFG extends live slit coverage for motor-record lifecycle, retries, homing, master/slave ownership, PVT capacity and invalid-build recovery, continuous sampling and PLC communication. Live qualification is separate from hardware-free CI.
* No change to the external EPICS/ESS motor module is included. The known SPMG Pause-to-Stop target synchronization discrepancy in the external motor-record behavior remains outside this release's changes.

# 11.2.1
* Current verification for Ex7062, MO7062

## Fast sampler

* Add finite synchronous capture through the dedicated `ecmcSampler` asyn port. Capture up to 32 channels and 65,536 samples per channel, with a configurable cycle divisor and a 600-second duration limit. Samples are taken after the safety plugin runs. Configuration and waveform readout run outside the cyclic thread. See [fast sampler](docs/fast-sampler.md).
* Support direct axis scalars, PLC scalars including writable variables, and physical EtherCAT input and output entries. Capture packed axis words through `axN.status` and `axN.control`. Axis words and integer EtherCAT entries accept a zero-based bit suffix, such as `ax5.status.3` for busy.
* Report the one-based source slot when the IOC rejects a source at Start or a source becomes invalid during capture. Export the sampler capability only after the asyn port is created successfully.
* Serialize IOC-shell `ecmcWriteParam` writes with the cyclic thread using the existing main asyn port lock.

## PLC and startup

* Increase the standalone PLC limit from 16 to 32. The cyclic loop visits only configured PLCs, in ascending ID order. Runtime PLC enable and disable remain available.
* Move the internal axis PLC index offset from 16 to 32. Axis-specific commands continue to accept the axis ID. Integrations that use raw numeric axis PLC indices must update those indices.
* Release ordinary plugins and C++ logic with the PLCs after common startup stabilization. Axis motion and position compare still wait for their per-axis startup checks. Motion sequences and PVT wait for all required axes. Retain the existing DS402 fault readiness and reset behavior.

# 11.2.1_RC1

## PLC and motor records

* Add read-only PLC variables `axN.mr.off` for the motor record's `.OFF` in engineering units, `axN.mr.dir` for `.DIR` (0 = normal, 1 = inverted), and `axN.mr.loaded` (1 once the motor record is bound to the axis). All three default to 0 before binding and on axes without a motor record. PLC reads use a lock-free per-axis cache.

* Expose compiled PLC source and registered variable names on the RTLogger port. Add on-demand snapshots of up to 32 registered values per request, with an IOC-wide limit of one diagnostic request per second. See [PLC metadata diagnostics](documentation/plc-metadata-diagnostics.md).

## EtherCAT, simulation, and startup

* Continue publishing EtherCAT timing PVs on the RTLogger port without making
  IOC startup or motion readiness wait for diagnostic publication.
* Start DC timing reads after required slaves reach OP and PDO working
  counters stabilize. Report blocking slave positions and incomplete PDO
  domains when EtherCAT startup times out.

* Add `EcGetSlaveSdoReadSupport(slave)` to check whether EtherLab discovered any SDOs before attempting optional startup reads. Skip CoE timing reads when no SDOs were discovered and retain direct ESC distributed-clock register discovery.
* Add scalar and array asynchronous SDO support to simulated slaves. Existing SDO records can use a zero-initialized per-device object dictionary with immediate transfers. See [simulation I/O](documentation/simulation-io.md).
* Release axis and standalone PLC execution after common IOC and bus stabilization. Allow initialized axes with latched operational faults to complete their motor-record startup handshake. See [IOC startup gate](documentation/ioc-startup-gate.md).

## EPICS and diagnostics

* Mitigate some PVXS warnings.
* Reduce realtime diagnostic overhead by moving selected axis log formatting to the logger worker and reducing repeated diagnostic work in the cyclic path.
* Make `ecmcDumpMotionState` capture a bounded scalar snapshot per axis during startup and runtime. Keep the full object graph available in configuration mode. Format and write the YAML after releasing the realtime mutex. See [motion object state dump](documentation/motion-object-state-dump.md).

# 11.2.0

## Motion and motor records

* Keep the axis busy throughout multi-stage homing, including between trajectory segments. The AtTarget monitor can still settle during those pauses.
* Update the CSP drive offset during homing sequence 15 so setting a new position reference does not move the drive or cause a following error.
* Set the motion command type before interpreting the target in PLC `mc_move_abs` and `mc_move_rel`. Switching between absolute and relative moves now interprets the target in the correct mode.
* Let the motor record publish completion when a move aborts before the first busy poll, without holding `DMOV` low for the normal startup delay.
* Reset the auto-disable timer and AtTarget latch when enabling an axis. Preserve pending motion through auto-enable and honor disable requests even when a motion command is ignored.
* Add opt-in `mc_set_ignore_disabled_motion_cmds(axis, ignore)` to ignore disabled motion commands without raising an error.
* Expose native soft-limit configuration independently of the motor record. Add motor-local soft-limit autosave restore alongside synchronized restore, retain the default enforcement of the ECMC limit range, and hold motion during startup restore.
* Add drive lookup-table correction and a readback of the active correction offset.
* Add optional motion execution on native target-position writes. The axis can start or retarget supported position moves subject to the usual motion checks.

## EtherCAT, simulation, and startup

* Add a memory-backed simulation I/O backend behind the same motion-link interface as EtherCAT. Expose typed simulation PVs for external device models and allow motion links to resolve data items configured later in startup. See [simulation I/O](documentation/simulation-io.md).
* Support byte-aligned `Cfg.EcAddDataDT` views within one simulated PDO entry. Reads and writes share the parent entry's storage. Bit-offset and cross-entry mappings remain unsupported.
* Accept scalar and array async SDO registration as no-ops in simulation. Simulation does not create async SDO objects or perform transfers.
* Add queued scalar SDO transfers and startup autosave restore support, improve restore ordering and readiness checks, and allow startup to abort if configured SDO restore fails. Add startup SDO string reads.
* Add encoder relay power control, readiness checks, selectable feedback modes, and handover to a backup encoder. See [encoder power](documentation/encoder-power.md).
* Correct IOC realtime status publication when realtime startup is deferred until after EPICS initialization.

## Diagnostics and regression checks

* Publish axis diagnostic text through the realtime logger port and serialize motion diagnostic dumps outside the realtime mutex.
* Harden filter sizes, memory-map initialization, EtherCAT path parsing, storage bounds, and lookup-table reload handling.
* Add hardware-free regression checks and CI coverage for controller startup, motion, EtherCAT data access, simulation, and PLC libraries.

# 11.1.1
* Fix overflow issue in motor interface

# 11.1.0
* Add PLC and C++ logic access to existing async SDO objects, including transfer requests, status, scalar values and individual array bytes. Resolve their RT object index by slave/name with `EcGetSdoRTObjectIndex` or `ecmcCpp::sdoFindRTObjectIndex`.
* Add `Cfg.EcAddSdoAsyncArray(slave, index, subindex, byteSize, alias)` for runtime byte-payload uploads/downloads through the existing asynchronous SDO implementation, with waveform PVs, actual upload length, and separate fixed-size download staging. See [runtime SDO arrays](documentation/runtime-sdo-arrays.md).
* Fix inclue path in ecmcPluginClient.h
* Make `Cfg.WriteEcEntryEcPath(<ec_path>,<value>)` convert values according to the entry datatype. F32/F64 entries now accept floating-point values, signed entries accept negative values, and integer parsing retains full 64-bit precision.
* Add support for configuring fixed PDO mappings while retaining the established `EcAddEntry` mapping workflow.
* Add `Cfg.EcAddEntryCyclicWrite(<to>,<from>)` to copy matching EtherCAT entry values every realtime cycle. Add the optional `force` parameter to bypass datatype matching and copy the smaller entry bit width: `Cfg.EcAddEntryCyclicWrite(<to>,<from>,<force>)`.
* Add `Cfg.EcReportEntryCyclicWrites()` to list configured cyclic writes, including source, destination, copied bit count, and force setting. Annotate `ecmcGrepParam` output with `r`, `w`, or `rw` when an EtherCAT parameter is used as a cyclic-write source, destination, or both.
* Restructure ecmc-owned `ecmcReport`, `ecmcGrepParam`, and `ecmcGrepRecord` output into a YAML-style hierarchy for easier debugging.
* Add an experimental runtime-editable motion sequencer. Sequences can be created, defined from startup commands or EPICS, compiled in a low-priority worker thread, armed, and executed from the main realtime cycle without changing existing motion behavior unless explicitly started.
* Give each motion sequence a dedicated asyn port with editable and readback step rows, command-line step syntax, compile/arm/start/stop/reset controls, validation status, and next/previous configured-step navigation.
* Add sequence actions for reset, power, homing, absolute/relative/velocity motion, halt, in-position and timed waits, scalar data-item writes and conditions, encoder homed-state updates, sequence exit, conditional branching, and unconditional goto.
* Support optional nonblocking sequence motion actions so multiple axes can be started independently and synchronized later with explicit wait steps. Velocity moves are nonblocking by default and can optionally wait for a velocity tolerance.
* Add sparse sequence step IDs, runtime step insertion/deletion, child-sequence calls, reusable sequence composition, and PLC functions for arming, changing the active step, and reading sequence status.
* Add PLC function `mc_ctrl_i_reset(<axis_id>,<reset>)` to reset an axis PID controller's integral part when `reset` is nonzero.
* Add `Cfg.SetAxisCntrlResetIAtRmp(<axis_id>,<enable>)` and `Cfg.SetAxisCntrlFreezeIAtRmp(<axis_id>,<enable>)`, with matching getters and `controller.resetIAtRmp` / `controller.freezeIAtRmp` YAML settings, to reset or freeze the PID integral part while an internal trajectory is busy.
* Add position- and time-based sequence triggers with eight predefined trigger IDs per sequence, scalar data-item outputs, pulse timing, completion waits, reverse-position ranges, and EPICS-visible soft-trigger counters.
* Add generic axis touch-probe support with arm, valid, position, sequence, event-time, and raw timestamp readbacks through asyn parameters and PLC helper functions.
* Add generic timed position-compare support for axis positions, including EtherCAT output/start-time entry links, lead-time scheduling, status readbacks, cancellation, and PLC helper functions.
* Add motion-sequencer parser commands:
  ```
  CreateMotionSeq                 SetMotionSeqStep
  SetMotionSeqStepText            InsertMotionSeqStep
  DeleteMotionSeqStep             CompileMotionSeq
  ArmMotionSeq                    StartMotionSeq
  StopMotionSeq                   ResetMotionSeq
  ReportMotionSeq

  SeqNop                          SeqWaitTime
  SeqRunSeq                       SeqArmPosTrigger
  SeqArmTimeTrigger               SeqWaitTriggerDone
  SeqReset                        SeqPower
  SeqHome                         SeqMoveAbs
  SeqMoveRel                      SeqMoveVel
  SeqHalt                         SeqWaitInPos
  SeqSetEncHomed                  SeqSetItem
  SeqWaitItem                     SeqExitItem
  SeqBranchItem                   SeqGotoStep
  ```
* Run sequence action processing before C++ logic and plugins, including the safety plugin, in each realtime cycle. Sequence compilation and EPICS/asyn editing remain outside the realtime thread.
* Add worker-thread JSON motion diagnostic dumps covering configured axes, axis groups, master/slave state machines, interlocks, command state, blockers, and retained transition/fault history. Add `tools/ecmcMotionDiagAnalyze.py` for offline analysis.
* Add per-axis motion command tracing for motor-record arrivals, ecmc motion requests, real execute attempts, last motor-record result/reason/error/cycle text, and master/slave block transitions. Include clear controls and optional counting of motor-record STOP and enable commands.
* Restore the per-axis troubleshooting command counters and expose motor-record request, motion-request, and executed-command counts through the realtime logger.
* Count absolute, relative, homing, velocity, and tweak requests arriving through the ecmc axis control word even when the request is later rejected or ignored.
* Reduce diagnostic overhead by publishing RT logger axis data only for configured axes and keeping diagnostic file output and asyn publication in the logger worker thread.
* Keep the motor-record message field focused on ecmc errors and warnings instead of overwriting it with normal moving/stopped state text.
* Trigger the motor-record interlock STOP notification only on the interlock rising edge, and make motor command sample-age handling safe across the 32-bit axis cycle-counter wrap.
* When resetting a stopped internal-source axis after a position-lag error, synchronize its internal trajectory start, setpoint, and target to the actual position to avoid immediately retriggering the same error.
* Harden the master/slave state machine with bounded prepare and master-disable waits, trajectory-source verification and recovery, lost-enable/error recovery, startup ownership validation, explicit transition reasons, retained fault history, and richer packed status metadata.
* Start the master auto-disable timeout only after the master group has reached target and is no longer busy, while keeping auto-disable enabled through the remainder of the disable transition.
* Add optional latched AtTarget handling for axis auto-disable. Once AtTarget
  has been observed, later AtTarget loss does not reset the disable timer. The
  latch resets on new motion or when the axis is disabled and defaults to off:
  ```
  Cfg.SetAxisAutoDisableAtTgtLtch(<axis_id>,<enable>)
  GetAxisAutoDisableAtTgtLtch(<axis_id>)
  ```
* Add a dedicated slave-control deadband for physical and virtual master axes.
  It controls the live reduced-torque signal forwarded to slaves independently
  of master AtTarget and auto-disable. Unconfigured tolerance and time default
  to the master axis AtTarget settings:
  ```
  Cfg.SetAxisMonSlvCtrlDbTol(<axis_id>,<tolerance>)
  Cfg.SetAxisMonSlvCtrlDbTime(<axis_id>,<cycles>)
  GetAxisMonSlvCtrlDbTol(<axis_id>)
  GetAxisMonSlvCtrlDbTime(<axis_id>)
  ```
* Extend the existing `ecmc.error.reset` global command parameter while keeping
  reset-all backward compatible: bit 0 resets all errors, bit 1 stops all
  configured axes, and bit 2 stops and disables all configured axes. Stop and
  disable requests are consumed by the realtime thread. ecmccfg exposes these
  commands as `MCU-StopAll` and `MCU-DisableAll`.
* Add optional startup ordering that allows EPICS to start before realtime execution, supporting restore workflows that must complete before ecmc motion and PLC processing begin.
* Add EtherCAT startup wiring diagnostics for configured slaves. The check now runs immediately after master scan, before realtime activation, and reports the master/slave being checked so wrong-port cabling can be identified even when later DC/timing startup fails.
* Print the ECMC configuration log buffer when EtherCAT startup times out, making startup diagnostics available even when application mode cannot be entered.
* Fix ecmccfg ESI `mbbiDirect` binary-input FLNK expansion so generated forward links no longer get a trailing `}`. This avoids EPICS 7.0.10 IOC startup hangs caused by malformed local CA links.

# 11.0.9
* Fix sync between ecmc and motor record (DMOV)
* Fix thread status bit

# 11.0.8
* Add IOC shell commands `ecmcReadParam(<paramName>)` and `ecmcWriteParam(<paramName>,<value>)` for scalar ecmc data items listed by `ecmcGrepParam`, including parameter alias lookup.
* Add IOC shell command `ecmcGetEcEntryChannelFromEcPath(<ecPath>,<envVar>)` to extract EtherCAT entry channel IDs into EPICS environment variables.
* Set the motor record `PROBLEM` bit when the axis is in an ecmc forward or backward soft-limit interlock.
* Add EtherCAT entry aliases with `Cfg.EcAddEntryAlias(<ecPath>,<alias>)` and `Cfg.EcAddEntryAlias(<slave>,<entry>,<alias>)`.
* Allow EtherCAT entry aliases to resolve through EtherCAT links, PLC expressions, C++ logic item bindings, plugin `ecmcDataItem` lookup, and EPICS/asyn record links.
* Allow multiple aliases per EtherCAT entry and reject aliases that conflict with other entries or existing asyn parameters.
* Extend `ecmcReport` and `ecmcGrepParam` to print parameter aliases, and allow `ecmcGrepParam` to match aliases.
* Add a global simulation entry namespace.
* Improve homing target-position handling by refreshing target position after homing and after encoder switch, and by using `atTarget`/busy state for homing post-move completion.
* Restore startup second-counter reporting.
* Improve `Cfg.LoadCppLogic` error handling and return C++ logic creation errors over the ABI.
* Add 64-bit and `UINT32TOFLOAT64` support for C++ logic/asyn integration.
* Add C++ logic helpers for EtherCAT state/timing, axis and axis-group status/control, data storage read/write/append, M2M shared-memory access, IOC state/exit requests, macro parsing, debug text publishing, and array/byte item bindings.
* Tighten `EcSlaveVerify` command parsing and support verifying against multiple product IDs and revision IDs.
* Restore PLC compile-error printout.

# 11.0.7
* Add LUT (lookup table) support for cpp-logic plugins
* Add the `cpp_logic` C/C++ runtime interface with loader support, dedicated asyn ports, EPICS bindings, string/array/waveform exports, macro parsing, helper headers, examples, and an offline substitutions generator.
* Add PLCopen-style motion-control runtime support and C/C++ helpers, including `MC_Power`, `MC_Reset`, `MC_MoveAbsolute`, `MC_MoveRelative`, `MC_MoveVelocity`, `MC_Home`, `MC_Halt`, and readback helpers.
* Add plugin and `cpp_logic` helpers for axis state queries, external axis sources, EtherCAT state/time/domain/status/frame-timing access, EtherCAT master indexes, tracing, retained values, timers, triggers, filtering, PID control, and bit handling.
* Add a realtime logger with a low-priority queue, asyn port access, source filtering, and debug/warning/error severity handling.
* Standardize and reduce runtime, startup, EtherCAT, motor-record, and motion log output.
* Improve motor-record and ecmc soft-limit synchronization, seed motor soft limits from ecmc at startup, reduce redundant soft-limit updates, and avoid soft-limit sync feedback.
* Fix soft-limit direction handling and improve soft-limit interlock reporting.
* Remove the duplicate forward soft-limit violation warning and use the sequencer setpoint soft-limit warning for virtual forward soft-limit violations.
* Fix the default encoder latch arm value for incremental encoder homing on index pulse.
* Improve master/slave handling with group stall monitoring, an overall master timeout, stall-counter reset at each master move, lost-enable handling, and support for accepting a new master command while transitioning to IDLE.
* Add support for starting PLCs after EPICS has started and fix the PLC debug-print flag.
* Fix PVT `setEnable` handling.
* Stabilize encoder delay compensation, fix encoder wrap arithmetic, and improve encoder wrap diagnostics.
* Use the current raw encoder value for motor record `EncAct`.
* Add support for floating point encoder actual-position EtherCAT entries (`F32`, `F64`).
* For floating point encoders, over/underflow handling, raw-mask filtering, and absolute-bit extraction are disabled. Encoder scaling and engineering offset are still applied.
* For floating point encoders, configured encoder `bits` and `absBits` are accepted but ignored, and a warning is printed during validation.
* Add support for floating point CSP drive position setpoints (`F32`, `F64`) when the selected CSP encoder actual-position entry uses the same EtherCAT datatype.
* Add support for floating point CSV drive velocity setpoints (`F32`, `F64`).
* Integer and unsigned encoder/drive behavior is unchanged. Existing integer raw-mask, abs-bit, overflow, CSV, and CSP paths are preserved.
* Add support for converted async SDO data types, including 64-bit converted async SDO values, and avoid strict-aliasing issues in EtherCAT floating point access.
* Floating point single-turn-absolute homing sequences are not supported and will fail validation.

# 11.0.6
* Fix issue with softlimits (actually fixed in ecmccfg). In certain cases verification of softlimits failed because enabling of softlimits was made before setting the softlimit value.
* Reset stall monitoring time counter for the case when update of target position is made during a move.

# 11.0.5
* Sync. softlimits between motor and ecmc (improvements, still WIP)
* Block motion command for a axis (bit in control word)

# 11.0.4
* Last Ilock now latches the first iLock of the last move command (excluding stop).

# 11.0.3
* Slave auto-disable in the MasterSlave state machine is now disabled by default. However, if auto-disable is not configured for all slave axes, auto-disable is still executed for slaved axes.
* Allow startup with a faulty or not-ready encoder.
* Fix busy state after PVT abort.
* Also allow `plc<id>` in PLC variable declarations (see "Support for variable declarations in plc code" below).
* Fix PVT trigger validation.
* Add several getter and setter commands in the command parser to allow runtime value changes through asyn records with readback.
* Add axis command that stops motion if any limit is engaged (useful for commissioning).
* Auto-enable stall monitoring. If the axis is not at target after 10 s or 15 times the duration of the last trajectory-busy motion, motion is stopped with an error.
* Better synchronization of motor record polling and commands.
* Remove `OK` printout after successful commands (saves rows in iocsh log).
* Wait for at-target before the auto-disable timer starts.
* Minor tweaks to master/slave state machine.
* Add a command to disable automatic error reset. By default, some errors are reset when enabling.
* Improved motor DMOV handling

# 11.0.2
## Add datatypes 
Add new data types for ethercat data that map ints as uints by xor of sign bit, useful for when using motion axes where normally encoder values are uints:
* EC_DT_S8_TO_U8    "S8_TO_U8"   // map +-2^7 to 0..(2^8-1) 
* EC_DT_S16_TO_U16  "S16_TO_U16" // map +-2^15 to 0..(2^16-1)
* EC_DT_S32_TO_U32  "S32_TO_U32" // map +-2^31 to 0..(2^32-1)
* EC_DT_S64_TO_U64  "S64_TO_U64" // map +-2^63 to 0..(2^64-1)

# 11.0.1
* Add command for adding simulated EtherCAT entries (max 32 can be added):
```
ecmcConfig "Cfg.EcAddSimEntry(<slave_id>,<name>,<type>,<value>)"

Example:
ecmcConfig "Cfg.EcAddSimEntry(3,NEW,U8,255)"
will give you a 8bit parameter named ec0.s3.NEW initialized to 255.
```
* Add plc variable `plc<id>.dbg` for controlling debug printouts. Accessible through a PV in the generic plc panel (accessible from ecmcMain.ui). NOTE: This bit should not be used for other purposes (it should always be safe to toggle this bit from a panel).
* Add plc functions to read clock/time related info:
```
  1. retvalue = ec_get_time_frm_src(
                             <clock_src_id>);  : System dependent clock id. Normally CLOCK_REALTIME=0, CLOCK_MONOTONIC=1.
     
     Returns current time in nano seconds for a certain clock source defined by clock_id.
     (from 1 Jan 2000, same as EtherCAT DC:s).
     If return value is equal or less than zero it should be considered to be an error.

  2. retvalue = ec_get_time_offset_mono():
     
     Returns current time offset in nano seconds if selected clock source is CLOC_MONOTONIC otherwise 0 monotonic.
```
* Add plc function to read if epics has started: "epics_get_started()".
* Add plc function to read epics hook state: "epics_get_state()".
* Add plc function to read if axis related hw is ready "mc_get_hw_ready(axIndex)"
* Add functionality to arm encoder latch with a control word instead of only a single bit:
```
During homing when latch needs to be armed then
the defined amount of bits of the control-word is
written to the encoder control word starting with
the bit defined when linking the encoder control word.
The start bit is defined when linking the encoder control
word entry.

ecmcConfigOrDie "Cfg.SetAxisEncHomeLatchArmControlWord(<axis_no>,<control>,<bitCount>)"
```

## Support for variable declarations in plc code

In order to make ecmc plc code simpler to read, support for declaring variables has been added. A declaration block needs to be added starting with "VAR" and ending with "END_VAR":
```
VAR
  <declarations>
END_VAR
<plc code>
```

The declaration needs to comply with the following syntax:
```
VAR
  <var_name> : <address>;
END_VAR
```

The following "addresses" are supported:
* global:
  - global.<name>
* static
  - static.<name>
* ethercat
  - ec<mid>
  - ec<mid>.s<sid>
  - ec<mid>.s<sid>.<name>
* motion:
  - ax<id>
  - ax<id>.traj
  - ax<id>.enc
  - ax<id>.drv
  - ax<id>.mon
  - ax<id>.traj.<name>
  - ax<id>.enc.<name>
  - ax<id>.drv.<name>
  - ax<id>.mon.<name>
* data storage:
  - ds<id>
  - ds<id>.<name>
* constants
  - <name>

The variables will then be replaced/substituted with the addresses during load time.

Example of plc file with declarations:
```
VAR
  // Globals
  gTest          : global.test;
  
  // Statics
  sTest          : static.test;
  
  // EtherCAT I/0
  actPos         : ${M}.s${DRV_SID}.positionActual01;
  mySlave        : ${M}.s${DRV_SID};
  coolingValveBO : ${M}.s${BO_SID=2}.binaryOutput02;
  
  // Axis data
  targetPos      : ax${AX_ID=1}.traj.targetpos;
  myAxis         : ax1;
  myTraj         : ax${AX_ID=1}.traj;
  
  // Data storage
  buffer         : ds${DS_ID=0};
  
  // Constants
  pi             : 3.1415;
END_VAR

coolingValveBO:=not(coolingValveBO);

println('mySlave.controlWord: ', mySlave.driveControl${CH=01});

if(myTraj.targetpos<>static.oldTarget) {
  println('new target: ',myTraj.targetpos );
};

static.oldTarget := myTraj.targetpos;

if(gTest+ 1 > 10+sTest+mySlave.positionActual01) {
  println('actPos:', actPos);
};

if(gTest+ 1> 10+mySlave.positionActual01) {
  println('actPos:', actPos);
};
static.pini:=1;

println('actPos:', actPos, ' myAxis enc: ', myAxis.enc.actpos+pi);
gTest += 1;

println('buffer index: ', buffer.index);
if(myTraj.setpos>0) {
    myTraj.setpos+=1;
}
```

As an example, the first row of the code section:
```
coolingValveBO:=not(coolingValveBO);
```
will be converted to:
```
${M}.s${BO_SID=2}.binaryOutput02:=not(${M}.s${BO_SID=2}.binaryOutput02);
```

# 11.0.0
* Add auto enable for axes at ioc start. Typical usecase, motion axis based on analog input and outputs (i.e. piezos):
  ```
  ecmcConfigOrDie "Cfg.SetAxisEnableAtStartup(<axisId>, <autoenable>)"
  ```
  The functionality is accessed in ecmccfg by the yaml key "axis.autoEnable.atStartup".
* Add commands to verify important SDO settings, like current for drives, have been set. This to minimize risc of burning motors but can also be used for other usecases:
  ```
  ecmcConfigOrDie "Cfg.EcSetSlaveNeedSDOSettings(<SlaveId>,<ChId>,<needSdoCfg>)"
  ecmcConfigOrDie "Cfg.EcSetSlaveSDOSettingsDone(<SlaveId>,<ChId>,<sdoSettingDone>)"
  ecmcConfigOrDie "Cfg.EcSetSlaveEnableSDOCheck(<SlaveId>,<enable>)"
  ```
  Typically, the Cfg.EcSetSlaveNeedSDOSettings() is called in the hardware snippet called by addSlave.cmd. This tells ecmc that the slave must have sdo configuration. In ecmccfg this command is added for most drives by default. The second command is normally executed by applyComponent.cmd after the settings have been written, telling ecmc that SDO cfg have been performed for a certain slave and channel. Validation will occur before going to realtime operation by checking that all calls to "EcSetSlaveNeedSDOSettings()" for a certain slave and channels have a corresponding call to "EcSetSlaveSDOSettingsDone()", if not, the ioc will not start. For two channel slaves, like EL7062, also the second channel needs to be configured even if it is not used, then use component "Generic-Ch-Not-Used" in applyComponent.cmd:
  ```
  ${SCRIPTEXEC} ${ecmccfg_DIR}addSlave.cmd,      "SLAVE_ID=3,HW_DESC=EL7062_CSP"
  ${SCRIPTEXEC} ${ecmccfg_DIR}applyComponent.cmd "COMP=Motor-Generic-2Phase-Stepper, CH_ID=1, MACROS='I_MAX_MA=1000, I_STDBY_MA=100, U_NOM_MV=24000,L_COIL_UH=3050,R_COIL_MOHM=2630'"
  ${SCRIPTEXEC} ${ecmccfg_DIR}applyComponent.cmd "COMP=Generic-Ch-Not-Used,          CH_ID=2"
  ```
  An alternative way of overriding is to use the ecmc commands directly:
  ```
  # Example slave 4, channel 2
  ecmcConfigOrDie "Cfg.EcSetSlaveSDOSettingsDone(4,2,1)"
  ```
  The functionality can also be enabled/disabled by the command "Cfg.EcSetSlaveEnableSDOCheck()".

* Default not reference abs encoder during a successful homing (change in ecmccfg)
* Add support for setting motion control parameters through motor record fields (PCOF, ICOF and DCOF). The values written to the motor record fields are multiplied by a factor of 100.0 (ecmc.kp = 100.0 * PCOF, same for I and D).
* Change moving axis flag to only be high when busy
* Add ecmc native auto enable and disable of axes:
```
 "Cfg.SetAxisAutoEnableTimeout(<axis_id>,<time_s>)"
 "Cfg.SetAxisAutoDisableAfterTime(<axis_id>,<time_s>)"
```
* Add tweak commands in axis control word (target position value will be used as tweak value):
   - bit 11: tweak bwd cmd
   - bit 12: tweak fwd cmd
* Add support for setting homing velocity through motor record HVEL field. The functionality must be enabled by setting PREFIX:MOTOR-HomUseHVEL to 1 (and HVEL field to a reasonable velocity). NOTE: This is NOT the preferred way of homing a motor. The preferred way is using the parameters saved in the encoder object. The velocity will be used if the defined homing sequence is not set to 14. If set to 14 the encoder parameters stored in the encoder object will be used.

## Breaking changes
Removed:
* getAxisStatusStructV2 
* Event*
* ComamndList*
* DataRecorder*
* Cleanup of axis interfaces (remove duplicate infos)
* Update of parameters (sync of ecmc and motor record interface)

## Add plc functions to set vel, acc ,dec, jerk from plc:
```
  1. error = mc_set_traj_vel(
                            <axIndex>,  : Axis index
                            <vel>       : Target velocity
                            );
  Set target velocity.

  2. error = mc_set_traj_acc(
                            <axIndex>,  : Axis index
                            <acc>       : Max acceleration
                            );
  Set max acceleration.

  3. error = mc_set_traj_dec(
                            <axIndex>,  : Axis index
                            <dec>       : Max deceleration
                            );
  Set max deceleration.
  note: mc_set_traj_dec() is only valid for trapez trajectory (trajectory.type=0). For s-curve trajectory mc_set_traj_acc() is used for both acceleration and deceleration.

  4. error = mc_set_traj_jerk(
                            <axIndex>,  : Axis index
                            <jerk>      : Max jerk
                            );
  Set max jerk.
  note: mc_set_traj_jerk() is only valid for s-curve trajectory (ruckig, trajectory.type=1)
```

##  Support to override limit and home switch from plc code.
If multiple limits switches is needed or some logic expression then the limits can be calculated in plc code. These commands were added to override the EtherCAT entries for the limits:
* PLCs: Always load FileIO lib and Vector lib

```
Cfg.SetAxisLimitSwitchBwdPLCOverride(int axis_no, int value);
Cfg.SetAxisLimitSwitchFwdPLCOverride(int axis_no, int value);
Cfg.SetAxisHomeSwitchPLCOverride(int axis_no, int value);
```
Note: Overridden limit switches must be set from plc code.

In ecmccfg the commands have been linked to the yaml configuration by using the 'plcOverride' keyword:
```
...
input:
  limit:
    forward: 'plcOverride'                            # Overridden, see plc code below
    backward: 'plcOverride'                           # Overridden, see plc code below
...
plc:
  enable: true                                        # Enable axis plc
  externalCommands: true                              # Allow axis to inputs from PLC  
  code:                                               # Sync code (appended after code in plc.file)
    - ax${AX_ID=1}.mon.lowlim:=ec_chk_bit(ec0.s$(DRV_SID).binaryInputs01,0) and ec_chk_bit(ec0.s$(DRV_SID).ONE,0);
    - ax${AX_ID=1}.mon.highlim:=ec_chk_bit(ec0.s$(DRV_SID).binaryInputs01,1) and ec_chk_bit(ec0.s$(DRV_SID).ONE,1);
  ..
```

## PVT
* Now the first and last points (for acc and dec)
are calculated based on the direction of motion for the nearby point.
* Add auto enable for axes (TODO, move code to axes object so that also normal ecmc axis can benefit).

### Triggering
Added support for profile move triggers as "defined" in the profileMove extension to motor record.
Two new commands added:
```
ecmcConfigOrDie "Cfg.LinkEcEntryToObject(<ethercat entry>,pvtctrl.trigger.output)"
ecmcConfigOrDie "Cfg.SetPVTControllerTrgDurMs(<trigger_duration_ms>)"
```
The commands are wrapped in the ecmccfg command pvtControllerConfig.cmd;
```
${SCRIPTEXEC} ${ecmccfg_DIR}pvtControllerConfig.cmd  "TRG_EC_ENTRY=ec0.s$(ECMC_EC_SLAVE_NUM).ONE.31, TRG_DUR_S=0.15"
```

## Add support for dual position control loop in CSP mode (in ecmc called CSP_PC)

### Description of use-case:
    Normally, in CSP-mode, no centralized position control will be executed,
    instead, the position control loop is moved to the drive. It's however
    possible to activate the centralized ecmc position loop also if needed.
    A use case could be a rotary servo motor (in CSP-mode) driving a stage equipped with 
    a linear encoder.

### Details:
    CSP normally must be based on the encoder connected to the drive/motor, in this 
    case the position control loop is only performed in the drive and ecmc
    will only send position setpoints. In order to enable (ecmc) position control
    on the linear encoder, then, also the linear encoder needs to be configured.
    In this example, the linear encoder is simulated with the same rotary encoder but 
    with a different scaling (in order for the two encoders to show different 
    values). The simulated linear encoder should be selected as primary (for control).
    The drive object still needs to know the drive actual position in order to send
    accurate position setpoints. This is done by selecting the encoder with 
    "ecmcConfigOrDie "Cfg.SelectAxisEncCSPDrv(<axis id>,<enc_id>)". 
    This encoder needs to have the proper scaling for the drive.
    The system will now also use the centralized ecmc position control loop,
    resulting in 2 position loops are activated, one in ecmc and one in the drive.
    In this case, the ecmc-PID parameters needs to be defined and then also tuned.
    Normally a PI controller is needed. The control output to the drive will be 
    a position setpoint that is controller by the normal ecmc PID controller.
    If the "Cfg.SelectAxisEncCSPDrv(<axis id>,<enc_id>)" is not executed or if the 
    primary encoder is selected, then the drive object will by default use the
    the primary encoder and the position loop in ecmc will be disabled (normal CSP).
    So, in order to use dual loops, the primary encoder and the CSP drive encoder 
    needs to be different.

The encoder connected to the drive needs to be configured with the "useAsCSPDrvEnc" like below:
```
encoder:
  desc: CSP drive encoder
  type: 1
  position: ec0.s$(DRV_ID).positionActual01
  numerator: 360
  denominator: 1048576  # 20bits
  bits: 32
  absBits: 32
  absOffset: -294100
  useAsCSPDrvEnc: 1    # use this encoder as CSP drive encoder
```
# ECMC 10.0.10
* Add possibility do enable/disable encoder velocity filter with "Cfg.SetAxisEncVelFilterEnable(<axis_id>, <enable>)"

# ECMC 10.0.9
* Add scale factor for encoder LUTs

# ECMC 10.0.4
* Add support for debian 12 (in wrapper makefile)
* Jump to version 10.0.4 to match ecmccfg

# ECMC 10.0.1
* Always load PLC fileIO lib (also includes vector support)
* Fix limit interlocks for axes in external trajectory source (slaved)

# ECMC 10.0.0
* Add plc support for generic lookup tables: 
```
  #- Create lookup table with ecmccfg:
  ${SCRIPTEXEC} ${ecmccfg_DIR}loadLUTFile.cmd     "FILE=./cfg/test.lut"


  # Access the LUT from PLC-code with:
  value = lut_get_value(
                         <lutObjIndex>,       : Lookup table object index
                         <index>              : Index to which a value should be interpolated
                         );
   
   Returns an interpolated value from the lookup table object, with "lutObjIndex", for the position "index" in table.
```

* Add beta support for PVT motion, profile move (motor record PVT extension). Only move is supported, not triggering yet.
* New plugin interface version. Needed in order to be able to use require to load plugins.
  - Change to plugins needed (name of interface needs to include module name).
* Add delay compensation for encoders (time between input of encoder and output of velo in drive)
  - Different encoders can have different delay times.
  - The functionality is default disabled.
```
Cfg.SetAxisEncDelayCyclesAndEnable(<axis_no>,<cycles>,<enable>)"
#Example: Set delay to 2.5 cycles for axis 1 and the current encoder being configured
Cfg.SetAxisEncDelayCyclesAndEnable(1,2.5,1)"
```
* IMPORTANT: Change encoder lookup table correction sign. The loaded table will be subtracted instead of added.
* Add plc functions to trigger motor record fields (over database):

```
 1.  mc_mr_set_sync(
                       <axis_id>, : Axis index
                       <sync>,    : Sync yes or no (1 or 0)
                       );
     1. Sync ecmc current setpoint with actual value (if not enabled and internal mode)
     2. Execute a motor record SYNC
     Note: The command only triggers once per ecmc cycle (with the latest value written to sync)
 
 2.  mc_mr_set_stop(
                       <axis_id>, : Axis index
                       <stop>,    : Stop yes or no (1 or 0)
                       );
     1. Execute a motor record STOP
     Note: The command only triggers once per ecmc cycle (with the latest value written to stop)

 3.  mc_mr_set_cnen(
                       <axis_id>, : Axis index
                       <enable>,  : Enable yes or no (1 or 0)
                       );
     1. Enable/disable motor record via CNEN field
     Note: The command only triggers once per ecmc cycle (with the latest value written to enable)

 4.  mc_grp_mr_set_sync(
                       <grp_id>, : Group index
                       <sync>,   : Sync yes or no (1 or 0)
                       );
     1. Sync ecmc current setpoint with actual value (if not enabled and internal mode)
     2. Execute a motor record SYNC
     Note: The command only triggers motor record maximum once per ecmc cycle (with the latest value written to sync)
 
 5.  mc_grp_mr_set_stop(
                       <grp_id>, : Group index
                       <stop>,   : Stop yes or no (1 or 0)
                       );
     1. Execute a motor record STOP
     Note: The command only triggers motor record maximum once per ecmc cycle (with the latest value written to stop)

 6.  mc_grp_mr_set_cnen(
                       <grp_id>, : Group index
                       <enable>, : Enable yes or no (1 or 0)
                       );
     1. Enable/disable motor record via CNEN field
     Note: The command only triggers motor record maximum once per ecmc cycle (with the latest value written to enable)
```
* Add plc functions to set and get homed bit of a specific encoder
```
 18.  mc_set_enc_homed(
                       <axis_id>,    : Axis index
                       <encoder_id>, : Encoder index
                       <homed>,      : Homed (value to set)
                      );
     Sets homed bit of a certain encoder. Returns error code.

 19.  mc_get_enc_homed(
                       <axis_id>,    : Axis index
                       <encoder_id>, : Encoder index
                      );
     Returns homed bit of a specific encoder or an error code (negative number)
```
* Add new monitoring functionality to detect axis stall:

```
# Enable stall monitoring.\n
#  
#  An axis is considered stalled if it not reaches attarget\n
#  within a certain time. The time can be defined in two ways:\n
#  1. A minimum timeout see "Cfg.SetAxisMonStallMinTimeOut()"\n
#  2. A factor of the last movement duration. The duration is\n
#     measured by counting cycles between busy high edge to\n
#     busy low edge (normally when trajectory generator is busy),\n
#     see "Cfg.SetAxisMonStallTimeFactor()".\n
#  If the timeout calculated based on the movement duration is\n
#  longer than the minimum timeout, then this time will be used.\n 
#  A stalled axis will be disabled.\n
#  
#  Only enabled when attarget monitoring is also enabled.\n
#  Example: 
#   1. The duration of the last movement is 1500 cycles (1.5s in 1kHz rate).\n
#   2. Time factor has default value of 10.0\n
#   3. The minimum timeout is set to 10s\n
#   4. The axis must be at target after 15s\n
#      if not, the drive will be disabled.\n
#
#  Params:\n
#    axisIndex  Axis index.\n
#    enable Enable monitoring of stall (default disabled)\n
#
#  returns 0 if success or otherwise an error code.\n
#
#  Example: Enable functionality for axis 7.\n
 ecmcConfigOrDie "Cfg.SetAxisMonEnableStallMon(7,1)" //Command string to ecmcCmdParser.c.\n
 

#  Set stall monitoring time factor.\n
# 
#  See setAxisMonEnableStallMon()\n
#  This function sets a time factor.\n
# 
#  Only enabled when attarget monitoring is also enabled.\n

#  Params:\n
#    axisIndex  Axis index.\n
#    timeFactor Time factor (default value 
#                       in ecmc is 10.0)\n
#
#  returns 0 if success or otherwise an error code.\n
#
#  Example: Set timefactor 10.0 for axis 7.\n
ecmcConfigOrDie "Cfg.SetAxisMonStallTimeFactor(7,100)"


#  Set stall monitoring minimum time out.\n
# 
#  See setAxisMonEnableStallMon()\n
#  This function sets a minimum timeout.\n
#  
#  Only enabled when attarget monitoring is also enabled.\n
#
#  Params:\n
#    axisIndex  Axis index.\n
#    timeCycles Minimum timeout (default value 
#                       in ecmc is 0.0)\n
#  returns 0 if success or otherwise an error code.\n
#  Example: Set 1000 cycles minimum stall timeout for axis 7.\n
ecmcConfigOrDie "Cfg.setAxisMonStallMinTimeOut(7,1000)"
```

# ECMC 9.6.8
* Change lookup table support to be defined in EGUs:
```
Cfg.LoadAxisEncLookupTable(<axis_no>,<filename>)
Cfg.SetAxisEncLookupTableEnable(<axis_no>,<enable>)
Cfg.SetAxisEncLookupTableRange(<axis_no>,<range>)
```

# ECMC 9.6.7
* When enabling an axis only update current setpoint if not attarget (or at first enabling of axis)
* Add lookup table support for calibration of encoders:
```
Cfg.LoadAxisEncLookupTable(<axis_no>,<filename>)
Cfg.SetAxisEncLookupTableEnable(<axis_no>,<enable>)

OBSOLETE.. Cfg.SetAxisEncLookupTableRawPosMask(int axis_no, uint64_t rawMask)
```

# ECMC 9.6.6
* Update encoder objects also when in encoder is in external/PLC source

# ECMC 9.6.3
Allow encoder error for non-primary encoder(s):
* Add asyn param for encoder error id (each encoder)
* Only primary encoder error id is propagated as axis error.

# ECMC 9.6.2
* Axis analog interlock: Support all ecmc datatypes (before only unsigned ints).
* Add iocsh function to get slave id from ec-path: ecmcGetSlaveIdFromEcPath(\<ec_path\>,\<var_result_slave_id\>). Example:
```
 ecmcGetSlaveIdFromEcPathHelp(ec1.s12.positionActual,RESULT)
 epicsEnvShow(RESULT)
 RESULT=12
```
* Add Plc functions :
```
# Get encoder hw ready (encIndex starts from 1):
mc_get_enc_ready(<axIndex>,<encIndex>);

# Set encoder actual position (encIndex starts from 1):
mc_set_act_pos(<axIndex>,<encIndex>,<position>);
```

# ECMC 9.6.1
* Increase allowed axis count from 64 to 128
* Sync MR if traj is external and busy.
* Add Plc function to SYNC all motor records belonging to a group (at next MR-poll), also syncs ecmc set and act if not enabled and internal source:
```
mc_grp_sync_act_set(<grpIndex>,<sync>);
```
# ECMC 9.6.0
* Default state of axis diag disabled
* Allow non primary encoder to be "not ready" during operation.
* Add command: "Cfg.WriteEcEntryEcPath(<ec_path>,<value>)"

## Add PLC function libs:
Add possibility to load function library to a plc object:
```
${SCRIPTEXEC} ${ECMC_CONFIG_ROOT}loadPLCLib.cmd,     "FILE=./plc/test.plc_lib, PLC_MACROS='OFFSET=3'"
```
The functions must be defined accordning to template: 
```
function <name>(<param1>,...<param5>) {
  <code body>;
}

also without param is allowed:
function <name>() {
  <code body>;
}

```
* For syntax of the "code body", check the exprtk website.
* Several functions can be defined in the same file.
* The parameters as well as the return value must be scalars, however, local vectors can be defined and used in calculations (initiations of vector can be done with MACROS, constants or parameters).
* "#" as a first char in a line is considered a comment (the line will be removed before compile).
* MSI: The lib file will be parsed through MSI allowing macro expansion, "include" and "substitute" commands. For more info check the msi documentation/help.

### Can be used in a function:
1. The parameters
2. Other functions (also recursive)
3. The normal ecmc function libs:
  * motion: mc_*
  * ethercat: ec_*
  * data storages: ds_*,
  * master 2 master: m2m_*
4. the exprtk functions libs:
  * println
  * print
  * open
  * close
  * write
  * read",  
  * getline
  * eof
 5. vectors in the calculations (but NOT as parameter or return value).

### "ecmc variables" can _NOT_ be  used/accessed in a functions:
1. EtherCAT I/0 direct access ec<mid>.s<sid>.*
2. Data storage variables: ds.*
3. Motion variables: ax<axid>.*
4. Static variables: static.*
5. Global variables: global.*
6. Vectors as parameter or return value (only first value will be passed).

### A function lib example
```
# Nothing fancy
function add(a,b,c,d,e) {
  println('This is add:            ',  a+b+c+d+e)
  return[a+b+c+d+e+${OFFSET=0}];
};

function prod(a,b,c,d,e) {  
  println('This is prod, add2 :    ',  add(a,b,c,d,e));
  println('This is prod, prod:     ',  a*b*c*d*e);
  return [a * b * c * d * e + ${OFFSET=0}];
};

# function with vector calcs (inside)
function testLocalArray(a) {
  var test[5]:={a,a,a,a,a};
  println('This is testLocalArray: ',test);
  return [dot(test,test)];
};

# function without arg
function one() {
  println('This is one:              ',1);
  return [1+${OFFSET=0}];
}

# function with ecmc function inside
function testm2m() {
  m2m_write(0,m2m_read(0)+${OFFSET=0});
  println('This is testmt2: elem 0: ',m2m_read(0));
}
```

# ECMC 9.5.4

* Allow plc-writes to axis extsetpos:
```
ax<id>.traj.extsetpos
```

* Add axis group funcions to check traj source:
```
1.  mc_grp_get_traj_src_ext(
                            <grp_id>, : Group index
                            );
   
   Returns true if all axes in the group have trajectory source set to external.

2.  mc_grp_get_any_traj_src_ext(
                                 <grp_id>, : Group index
                               );
    Returns true if at least one axis in the group have trajectory source set to external.
```

* Add group function to set allow encoder/trajectory source change when axis is enabled;
```
1.  mc_grp_set_allow_src_change_when_enabled(
                                              <grp_id>, : Group index
                                              <allow>,  : Allow change of source
                                             );
    Allow source change for trajectory and encoder when axis is enabled.
```

# ECMC 9.5.3
* Fix uint322Float64 command
* Updates to ecmccfg

# ECMC 9.5.2
* Updates to ecmccfg to facilitate "auto-generation" of GUI.
* Only restore poslag monitoring when needed (during external homing)

# ECMC 9.5.1
* Fix issues with homing
* Make external triggered homing sequence more robust (and compatible with SmarACT MCS2 EtherCAT version)
* Allow disabling of position lag monitoring (following error) during external homing sequence

# ECMC v9.5.0
* Add funcion to get an ecmcAxisBase object based on axis index

## Axis groups
Added support for grouping axes

Groups are configured by the following commands:
1. Add an group : "Cfg.AddAxisGroup(groupName)"
2. Add an axis to a group by group name : "Cfg.AddAxisToGroupByName(axisIndex,groupName)"
3. Add an axis to a group by group index :"Cfg.AddAxisToGroupByIndex(axisIndex,groupIndex)"
5. Read group index by group name : "GetAxisGroupIndexByName(groupName)"

### PLC interface
```
1.  mc_grp_get_enable(
                     <grp_id>,         : Group index
                     );
   
   Returns true if all axes in the group have the enable bit set, else false.
   Note: The axes do not need to be enabled if this function returns true, see mc_grp_get_enabled().

2.  mc_grp_get_any_enable(
                     <grp_id>,         : Group index
                     );
   
   Returns true if at least one axis in the group has the enable bit set, else false.

3.  mc_grp_get_enabled(
                     <grp_id>,         : Group index
                     );
   
   Returns true if all axes in the group are in enabled state, else false.

4.  mc_grp_get_any_enabled(
                     <grp_id>,         : Group index
                     );
   
   Returns true if at least one axis in the group is in enabled state, else false.

5.  mc_grp_get_busy(
                     <grp_id>,         : Group index
                     );
   
   Returns true if all axes in the group are in busy state, else false.

6.  mc_grp_get_any_busy(
                     <grp_id>,         : Group index
                     );
   
   Returns true if at least one axis in the group is in busy state, else false.

7.  mc_grp_get_any_error_id(
                     <grp_id>,         : Group index
                     );
   
   Returns error id if at least one axis in the group is in error state, else zero.

8.  mc_grp_set_enable(
                     <grp_id>,         : Group index
                     <enable>          : Enable state
                     );
   
   Sets enable for all axes in group.
   Returns 0 or error id.

9.  mc_grp_set_traj_src(
                     <grp_id>,         : Group index
                     <source>          : Trajectory source (0 = internal, 1 = external/PLC )
                     );
   
   Sets trajectory source for all axes in group.
   Returns 0 or error id.

10.  mc_grp_set_enc_src(
                     <grp_id>,         : Group index
                     <source>          : Encoder source (0 = internal, 1 = external/PLC )
                     );
   
   Sets encoder source for all axes in group.
   Returns 0 or error id.

11.  mc_grp_reset_error(
                     <grp_id>,         : Group index
                     );
   
   Resets error of all axes in group.   

12.  mc_grp_set_error(
                     <grp_id>,         : Group index
                     <error_id>        : Error Id
                     );
   
   Set error id of all axes in group.

13.  mc_grp_set_slaved_axis_in_error(
                     <grp_id>,         : Group index
                     );
   
   Set error id of all axes in group to ERROR_AXIS_SLAVED_AXIS_IN_ERROR (0x1432B)

14.  mc_grp_halt(
                     <grp_id>,         : Group index
                     );
   
   Halt all axes in group (only works if traj source = internal/0)

15.  mc_grp_axis_in_grp(
                     <grp_id>,         : Group index
                     <axis_id>,        : Axis index
                     );
   
   Returns true if axis is in group, else false.

16.  mc_grp_size(
                     <grp_id>,         : Group index
                     );
   
   Returns the number of axes in group.

```

# ECMC v9.4.0
* Add axis error reset at positive setEnable flank

# ECMC v9.3.0
* Add support for limiting velocity. For use with plugin ecmc_plugin_safety.

# ECMC v9.2.0
* Add support for connection/interfacing to external safety system/PLC (also see plugin ecmc_plugin_safety)
* Add function to list asyn parameters in a compact way by setting details to -1. Valid for ecmcReport and ecmcGrepParam iocsh commands.
```
c6025a> ecmcGrepParam *s2* -1
####################################################################:
ecmc parameters that fit pattern *s2*:
p[38] = ec0.s2.encoderStatus01
p[39] = ec0.s2.positionActual01
p[40] = ec0.s2.encoderLatchPostion01
...
```
* Add asyn conversion command to convert uint32 to doubles: UINT32TOFLOAT64:
```
field(INP,  "@asyn(${PORT},${ADDR=0},${TIMEOUT=1})CMD=UINT32TOFLOAT64/TYPE=asynFloat64/ec0.s1.timestamp01?")
```
* Add plc functions to set an axis error code:
```
# Set general error
mc_set_axis_error(<axis_id>,<error_code>);

# Set axis error that indicates that a slaved axis is in error state.
mc_set_slaved_axis_in_error(<axis_id>);
```
* Auto reset ERROR_AXIS_NOT_ENABLED in setEnable function.
* Set general error interlock bit
* Remove not homed error in ecmcMotorRecord.cpp

# ECMC v9.1.0
* Add analog interlock to motion axes (intended for use with temperature sensors):
```
ecmcConfigOrDie "Cfg.LinkEcEntryToObject(<ethercat entry>,"ax<axis id>.mon.analoginterlock")"
ecmcConfigOrDie "Cfg.SetAxisMonEnableAnalogInterlock(<axis id>,<1/0>)"
ecmcConfigOrDie "Cfg.SetAxisMonAnalogInterlockPolarity(<axis id>,<0=low is ok (high bad), 1=high is ok (low bad)>)"
ecmcConfigOrDie "Cfg.SetAxisMonAnalogInterlockRawLimit(<axis id>,<raw value limit for trip>)"        
```
* Allow asyn param names/aliases with dots '.' (mainly used for EcDataItems)
* Ensure no duplication of asyn parameter names
* Removed info printouts for epics state and linked parameters
* Add commands for setting controller deadband (defaults to atTargetTol and atTargetTime):
```
    ecmcConfigOrDie "Cfg.SetAxisCntrlDeadband(<axis_id>,<tol>)"
    ecmcConfigOrDie "Cfg.SetAxisCntrlDeadbandTime(<axis_id>,<time>)" 
```
  the function allows to have 0 deadband for control and at the same time have a atTarget tolerance (for motor record)
* Add printout of data rawvalue (8byte) for ecmcGrepParam and ecmcReport.
* Add asyn params to control acceleration and deceleration
* Add command to offset raw velocity setpoints (for axes). One usecase can be to offset the zero velocity setpoint output of analog outputs:
```
ecmcConfigOrDie "Cfg.SetAxisDrvVelSetOffsetRaw(<axis_id>,<offset>)"

```
* Add command that adds an SDO object with a predefined type, up to 8 bytes:

Example: Write signed 64bit int 
```
ecmcConfigOrDie "Cfg.EcAddSdoDT(<slave index>,<sdoindex>,<sdosubindex>,<valuestring>,<datatypestring>)" 
#  0x8030:08, rwrwrw, int64, 64 bit, "Calibration position" for EP7211-0034
ecmcConfigOrDie "Cfg.EcAddSdoDT(11,0x8030,0x8,-1234,S64)"

# Verification
ethercat upload -p11 -m0 0x8030 0x8
0xfffffffffffffb2e -1234
```
* Remove reset of attarget bit when error reset is executed
* Fix of brake not engaging when drive loose power
* At traj source change then set target pos to setpos

## Add iocsh command for if statements:
1. ecmcIf(\<expression\>,\<optional true macro\>,\<optional false macro\>)
2. ecmcEndIf(\<optional true macro\>,\<optional false macro\>)

### ecmcIf(\<expression\>,\<optional true macro\>,\<optional false macro\>)
ecmcIf() set two macros depending on the value of the evaluated expression. If it evaluates to true:
1. IF_TRUE=""        Allows execution of a line of code   
2. IF_FALSE= "#-"    Block execution of a line of code

If expression evaluates to false:
1. IF_TRUE="#-"      Block execution of a line of code
2. IF_FALSE= ""      Allows execution of a line of code

Note: These macros are the default names (but can be changed by assignment of the last two params in the call to ecmcIf()):
1. IF_TRUE for true
2. IF_FALSE for false

### ecmcEndIf(\<optional true macro\>,\<optional false macro\>)
The ecmcEndIf() command unsets the last used macros (for true and false). If different names are passed as arguments, those macros are unset (for nested if statements).

### Example syntax
Example 1:
```
ecmcIf("<expression>")
${IF_TRUE} # Code to execute if expression eval true
#- else
${IF_FALSE} # Code to execute if expression eval false
ecmcEndIf()
```
Example 2:
```
ecmcIf("$(VAL1)=$(VAL2)")
${IF_TRUE}epicsEnvSet(IS_EQUAL,"1")
#- else
${IF_FALSE}epicsEnvSet(IS_EQUAL,"0")
ecmcEndIf()
```
Note: For nested calls to ecmcIf() and ecmcEndIf() optional macros must be used.

## Update of encoder handling
* Add asyn parameter to select primary encoder (for control). This parameter will also set the index of homing encoder. 
```
ax<id>.primencid
```
* The axis actpos and actvel always shows values based on the primary encoder.
* The axis actpos01..08, actvel01..08 shows the individual encoder values.
* Remove concept with homing encoder. The homing encoder is always the primary encoder.
* Add asyn param to switch encoder

The update is done in order to make it simpler to for instance switch between open loop and closed loop for steppers.

## Allow several domains:

Add domain: All entries configured after this call will belong to th new domain:
```
ecmcConfigOrDie "Cfg.EcAddDomain(<exe_cycles>,<exe_offset>)"
```
The domain can be configured to execute at slower rates than the default ec rate and with offsets.

The domain can be configured to be allowd to be offline:
```
ecmcConfigOrDie "Cfg.EcSetDomainAllowOffline(1)"
```
Note: If the domain is offline, ecmc will start even if the slaves in the domain are not connected to the bus.

Note: Axes which are using data from a domain will be interlocked if the domain status is not OK.

The ecmccfg commands addDomain.cmd wraps this functionality:
```
addDomain.cmd "ALLOW_OFFLINE=<allow>, EXE_RATE=<rate>,EXE_OFFSET=<offset>"
```
All parameters are optional.

A new plc function is added to allow supervision of the domain states:
```
ec_get_dom_state(<dom_index>)
```
## master 2 master communication:
By default a buffer of 128 doubles can be used for communication between different masters by plc functions:
```
m2m_write(<index>,<value>)     : write a value to an index in the buffer (index must be 0..119)
m2m_read(<index>)              : read a value at an index in the buffer (index must be 0..119)
m2m_stat()                     : check that connection to memory is ok.
m2m_err_rst()                  : reset any error
m2m_get_err()                  : get error code
m2m_ioc_ec_ok(<master_index>)  : ioc/master ethercat status ok/operational. 1==op, 0==not op, -1==error
m2m_ioc_run(<master_index>)    : ioc/master running (negative master id is ioc:s without ec master)
```
## Add extra set of controller parameters
Use different controller parameters depending on distance to target. This can be useful in for instance systems with backlash.

The command to configure this is:
```
"Cfg.SetAxisCntrlInnerParams(axis_no, kp, ki, kd, tol);
```
If distance to target is within +-tol then these controlelr parameters will be used. 

In ecmccfg-jinja, the configuration looks like below (the inner section):
```
controller:
  Kp: 10
  Ki: 0.1
  Kd: 0.25
  inner:
    tol: 1.0
    Kp: 10
    Ki: 0.1
    Kd: 0.25
```
## Add jinja script for adding extra encoder (in ecmccfg)

```
${SCRIPTEXEC} ${ECMC_CONFIG_ROOT}loadYamlEnc.cmd, "FILE=./cfg/enc1.yaml"
```
enc1.yal:
```
encoder:
  numerator: 360
  denominator: 12800
  type: 1         # Type: 0=Incremental, 1=Absolute
  bits: 16        # Total bit count of encoder raw data
  absOffset: 82.801    # Encoder offset in eng units (for absolute encoders)
  position: ec0.s4.positionActual01  # Ethercat entry for act-pos (encoder)
```
For more info on extra encoders, read further down in this file.

# ECMC 9.0.0
* Fixes to brake control
* Add asynparameter command to set encoder position (ax.setencpos). Useful for save/restore
* Block "Cfg.CreateAxis()" for already created axis 
* Add command for delaying the OK status for the ethercat bus at startup. Could be useful to allow dc clocks to stabilize or for slaves that not report correct data even though reporting OP:
```
"Cfg.EcSetDelayECOkAtStartup(<milliseconds>)"
```
* Add asyn param for thread status:
  * memlockOK 
  * prioOK
* Assign velo to ecmc target velo asyn param (non motor record interface)
* Add rw asyn and plc access to controller PID parameters:
```
ax<id>.ctrl.kp
ax<id>.ctrl.ki
ax<id>.ctrl.kd
ax<id>.ctrl.kff
```

* Add command for enabling/disabling alarm when at softlimit:
```
Cfg.SetAxisEnableAlarmAtSoftLimit(int axis_no, int enable)
```
* Add command "Cfg.EcApplyConfig()" without master index as parameter. ecmc only allows one master per ioc.
* Return error if cmddata is not valid for the current motion command (at execution).
* Add command to allow change of encoder and trajectory source when axis is enabled:
```
Cfg.SetAxisAllowSourceChangeWhenEnabled(int axis_no, int allow)
```
## Add support for reading and writing SDO:s in runtime

The "Cfg.EcAddSdoAsync()" can be used to add a SDO to be read or written dunring runtime:
```
ecmcConfigOrDie "Cfg.EcAddSdoAsync(<slave>,<index>,<subindex>,<datatype>,<alias>)"
```
The command generates 5 asyn parameters:
```
ec<masterid>.s<slaveid>.sdo.<alias>.writecmd
ec<masterid>.s<slaveid>.sdo.<alias>.readcmd
ec<masterid>.s<slaveid>.sdo.<alias>.value
ec<masterid>.s<slaveid>.sdo.<alias>.error
ec<masterid>.s<slaveid>.sdo.<alias>.busy
```

### Process to write data
1. Write data to PV linked to "ec<masterid>.s<slaveid>.sdo.<alias>.value"
2. Ensure there is a positive edge on the PV linked to "ec<masterid>.s<slaveid>.sdo.<alias>.writecmd"
3. Check for errors in PV linked to ec<masterid>.s<slaveid>.sdo.<alias>.error

### Process to read data
1. Ensure there is a positive edge on the PV linked to "ec<masterid>.s<slaveid>.sdo.<alias>.readcmd"
2. Check for errors in PV linked to ec<masterid>.s<slaveid>.sdo.<alias>.error
3. Read data from PV linked to "ec<masterid>.s<slaveid>.sdo.<alias>.value"

### ecmccfg command addEcSdoRT.cmd 

The "addEcSdoRT.cmd" ecmccfg comand can be used to register a async SDO and generate PVs. Example for drive voltage setting if an EL7031 drive:
```
# Add RT SDO for reading writing voltage setting in terminal
${SCRIPTEXEC} ${ecmccfg_DIR}addEcSdoRT.cmd, "SLAVE_ID=${DRV},INDEX=0x8010,SUBINDEX=0x3,DT=U16,NAME=DrvVlt"
```

This call will generate the following PVs (corresponding to the above asyn params):
```
c6025a:m0s004-SDO-DrvVlt-WrtCmd
c6025a:m0s004-SDO-DrvVlt-RdCmd
c6025a:m0s004-SDO-DrvVlt-Val
c6025a:m0s004-SDO-DrvVlt-ErrId
c6025a:m0s004-SDO-DrvVlt-Bsy
```

## Multi encoder support

### General
Support for multiple encoders for axis objects added, max 8 encoders/axis. The following commands added to ecmc:
```
* "Cfg.AddAxisEnc(${ECMC_AXIS_NO})"
* "Cfg.SelectAxisEncPrimary($(ECMC_AXIS_NO),${ECMC_ENC_PRIMARY_ID=-1})"
* "Cfg.SelectAxisEncHome($(ECMC_AXIS_NO),${ECMC_ENC_HOME_ID=-1})"
* "Cfg.SelectAxisEncConfig($(ECMC_AXIS_NO),${ECMC_ENC_CFG_ID=-1})"
* "GetAxisEncConfigIndex($(ECMC_AXIS_NO))"
* "Cfg.SetAxisEncRefToOtherEncAtStartup($(ECMC_AXIS_NO),${ECMC_ENC_REF_TO_ENC_AT_STARTUP_ID=-1})"
* "Cfg.SetAxisEncEnableRefAtHome($(ECMC_AXIS_NO),${ECMC_ENC_REF_AT_HOME=-1})"
* "Cfg.SetAxisEncMaxDiffToPrimEnc($(ECMC_AXIS_NO),${ECMC_ENC_MAX_DIFF_TO_PRIM_ENC=0})"
```
The Cfg.CreateAxis() command will create one encoder with index 0, backwards compatible. This encoder is the default the encoder used for control (primary encoder) and also the encoder used during the defined homing sequence, if any. If an extra encoder is needed the Cfg.AddAxisEnc() can be executed. After an execution of Cfg.AddAxisEnc() all following encoder confguration commands will be applied to the newest encoder. If configuration of another encoder is needed then the "Cfg.SelectAxisEncConfig()" command can be used to switch the encoder being configured.

### Control
The primary encoder,used for control can be changed with the command "Cfg.SelectAxisEncPrimary()", defaults to encoder index 0:

Example: Set encoder with index 2 (the third encoder) to primary encoder for axis 1
```
ecmcConfigOrDie "Cfg.SelectAxisEncPrimary(1,2)"
```

### Homing / referencing
The encoder used for homing can be defined with the command "Cfg.SelectAxisEncHome()", defaults to encoder index 0.

If the primary and homing encoder are not the same, then during homing a temporary switch of encoder will occur. This can result in a step in actual position value. After homing control will be switched back to the primary encoder.

Example: Use encoder with index 3 for homing of axis 1
```
ecmcConfigOrDie "Cfg.SelectAxisEncHome(1,3)"
```
Encoders can be referenced to the value of another encoder at startup. Could be useful if one encoder is absolute and one is incremental, to reference the incremental to the value of the absolute encoder. This feature is configured by the "Cfg.SetAxisEncRefToOtherEncAtStartup()" command.

Example: Reference encoder 2 to the value of encoder 1 for axis 3
```
# Select encoder to configure
ecmcConfigOrDie "Cfg.SelectAxisEncConfig(3,2)"
# Encoder 2 selected, reference it to encoder 1 at startup
ecmcConfigOrDie "Cfg.SetAxisEncRefToOtherEncAtStartup(3,1)"
```
Encoders can also be referenced to the value of other encoders after a successful homing sequence (of any encoder). This feature can be enabled by the "Cfg.SetAxisEncEnableRefAtHome()" command:

Example: Allow referencing of encoder 1 after successful homing axis 3
```
# Select encoder to configure
ecmcConfigOrDie "Cfg.SelectAxisEncConfig(3,1)"
# Encoder 1 selected, enable to reference it:
ecmcConfigOrDie "Cfg.SetAxisEncEnableRefAtHome(3,1)"
```

### Monitoring
The difference between each encoder and the primary encoder can be monitored by setting the maximum allowd difference with the "Cfg.SetAxisEncMaxDiffToPrimEnc()" command. Monitoring will only be executed between encoders being homed. If the deviation is higher than defined, the axis will be interlocked and thereby stopped.

Example: Allow a maximum difference of 0.1 between encoder 2 and the primary encoder for axis 4:
```
# Select encoder to configure
ecmcConfigOrDie "Cfg.SelectAxisEncConfig(4,2)"
# Encoder 2 selected, set maximum position difference:
ecmcConfigOrDie "Cfg.SetAxisEncMaxDiffToPrimEnc(4,0.1)"
```
### Example

For complete example see: "ecmccfg/examples/test/multi_encoder/"

The simplest way to create an additional encoder is to use the ecmccfg command addEncoder.cmd directly after configuration of the axis:
```
epicsEnvSet("DEV",      "$(IOC)")
$(SCRIPTEXEC) ($(ecmccfg_DIR)configureAxis.cmd, CONFIG=./cfg/linear_1.ax)

# Add extra encoder to axis 1 (open loop counter)
$(SCRIPTEXEC) ($(ecmccfg_DIR)addEncoder.cmd, CONFIG=./cfg/axis_1_enc_1.enc)
```
The encoder configuration file supplied to addEncoder.cmd should look like this:
```
epicsEnvSet("ECMC_ENC_SCALE_NUM"               "60")
epicsEnvSet("ECMC_ENC_SCALE_DENOM"             "12800")
epicsEnvSet("ECMC_ENC_TYPE"                    "0")                        # Type: 0=Incremental, 1=Absolute
epicsEnvSet("ECMC_ENC_BITS"                    "16")                       # Total bit count of encoder raw data
epicsEnvSet("ECMC_ENC_ABS_BITS",               "0")                        # Absolute bit count (for absolute encoders) always least significant part of ECMC_ENC_BITS
epicsEnvSet("ECMC_ENC_ABS_OFFSET"              "0")                        # Encoder offset in eng units (for absolute encoders)
epicsEnvSet("ECMC_EC_ENC_ACTPOS",              "ec0.s7.positionActual01")  # Ethercat entry for actual position input (encoder)
epicsEnvSet("ECMC_EC_ENC_RESET",               "")                         # Reset   (if no encoder reset bit then leave empty)
epicsEnvSet("ECMC_EC_ENC_ALARM_0",             "")                         # Error 0 (if no encoder error bit then leave empty)
epicsEnvSet("ECMC_EC_ENC_ALARM_1",             "")                         # Error 1 (if no encoder error bit then leave empty)
epicsEnvSet("ECMC_EC_ENC_ALARM_2",             "")                         # Error 2 (if no encoder error bit then leave empty)
epicsEnvSet("ECMC_EC_ENC_WARNING",             "")                         # Warning (if no encoder warning bit then leave empty)

# This encoder (enc 1) will be referenced to encoder 0 at startup (set to -1 to not change setting)
epicsEnvSet("ECMC_ENC_REF_TO_ENC_AT_STARTUP_ID",  "-1")

# Encoder index for closed loop control (set to -1 to not change setting)
epicsEnvSet("ECMC_ENC_PRIMARY_ID",  "-1")

# Encoder index for homing, the specified homing seq will be executed based on this enc. (set to -1 to not change setting)
epicsEnvSet("ECMC_ENC_HOME_ID",  "1")

# Reference this encoder ar homing (set to -1 to not change setting)
epicsEnvSet("ECMC_ENC_REF_AT_HOME",  "1")

# Maximum position diff between this encoder and primary (set to 0 to disable)
epicsEnvSet("ECMC_ENC_MAX_DIFF_TO_PRIM_ENC",  "0.05")
```

# ECMC 8.0.1
* Fixes to brake control

# ECMC 8.0.0

* Add support for jerk limited trajectories based on ruckig (https://github.com/pantor/ruckig).
  Trapezoidal trajectories still supported and default in ecmccfg. Ruckig module is now a dependency.
  
  Note S-curve trajectory restrictions: On the fly velocity target changes not allowed when positioning (blocked).
  
* Update of trajectory generator to allow "on the fly" update of target position and target velocity (trapetz).
  
* Ensure that master is not scanning slaves at startup. If scanning then wait until scan is finished (with timeout).  

* Remove commands Cfg.SetOpMode() and GetOpMode(). Obsolete and not used.

* Add command "Cfg.SetAxisHomePosition()", same as Main.Mx.fHomePosition (try to phase out this old syntax)

* Add possibility to run motion without motor record.

Control params:
```
ax<id>.control
ax<id>.command
ax<id>.cmddata
ax<id>.targpos
ax<id>.targvelo
```

Status params:
```
ax<id>.status
ax<id>.actpos
ax<id>.setpos
ax<id>.poserr
ax<id>.diagnostic
```

Examples and more info are available in:
ecmccfg/examples/test/motionWithoutMotorRecord/

* Brake handling: 
  - Engage brake if not enabled
  - Start counting open delay when drive enabled goes high (instead of enable cmd).
* Reset axis enable cmd if ethercat in error state (prevent re-enable when ethercat returns to OK)
* Add command to set drive timeout for enabled and DS402 state machine: "Cfg.SetAxisDrvStateMachineTimeout(int axis_no, int seconds)"
* Fix of absolute encoder reading at ioc startup

# ECMC 7.0.1
* Add homing seq 25 (same as 15 but not blocked by motor record and reserved for save/restore). The sequence will just set a new position.
* Add axisType in status word
* Fix moving bit in motor record poll

# ECMC 7.0.0
* New release to match ecmccfg 7.0.0
* Add functionality to move to a position after success full homing procedure.
  The functionality is configured by the following two commands:
  ```
  1. ecmcConfigOrDie "Cfg.SetAxisHomePostMoveEnable(<axis_id>, <enable>)"                 # default disabled
  2. ecmcConfigOrDie "Cfg.SetAxisHomePostMoveTargetPosition(<axis_id>,<target position>)" # default 0.0
  ```
  
* Add homing seq 7..10:
  - seq 7 : Ref at first rising edge of home sensor moving in backward direction. 
  - seq 8 : Ref at first rising edge of home sensor moving in forward direction.
  - seq 9 : Ref at center of home sensor rising edges:
    1. Move backward 
    2. latch encoder position at rising edge of homesensor
    3. continue move backward until falling edge of homsensor, then stop
    4. Move forward and latch encoder position at rising edge of home sensor, then stop
    5. Reference at centerpoint between the two latched positions to homeposition value.
  - seq 10: Ref at center of home sensor rising edges:
    1. Move forward 
    2. latch encoder position at rising edge of homesensor
    3. continue move forward until falling edge of homsensor, then stop
    4. Move backward and latch encoder position at rising edge of home sensor, then stop
    5. Reference at centerpoint between the two latched positions to homeposition value.
  
  Note: Polarity of home sensor can be changed with the following command:
  ```
  "Cfg.SetAxisMonHomeSwitchPolarity(int axisIndex, int polarity)";
  # polarity==0 is NC (default)
  # polarity==1 is NO
  ```

## Migration  guide (6.x.x to 7.0.0)

Version 7 of ecmc and ecmccfg is intended to be more flexible in PV naming making it possible to follow for instance the ESS naming standard. At the same time a more systematic/generic approach to naming has been implemented making use of macros easier. Because of these changes v7 is not compatible with v6. The last version of ecmc and ecmccfg with the old naming is v6.3.3.

### What has changed
The changes are described in detail in this file: [Naming Convention](https://github.com/icshwi/ecmccfg/blob/master/namingConvention.md)

These changes will mainly affect:
1. Default ecmc PV names
2. ecmc parameter names

#### 1. PV names
Updated PV names affects:
1. Local databases accessing data from ecmc PV:s
2. OPIs accessing data from ecmc PVs
3. Archiving configuration 

Example of updated PV name:
```
Old:
IOC_TEST:ec0-s6-EL5101-Enc-PosAct

New:
IOC_TEST:m0s006-Enc01-PosAct
```

#### 2. ecmc parameter names
Updated ecmc parameter names affects:
1. Local databases accessing data directly from ecmc parameters
2. EtherCAT variables in ecmc PLC:s
3. Motion configuration links to hardware (in both normal *.ax files and sync files. *.sax)

Example of updated ecmc parameter name:
```
Old:
ec0.s5.BI_7

New:
ec0.s5.binaryInput07
```

Example of needed update in PLC code and sync files:
```
Old:
ec0.s5.BO_7:=ec0.s1.CH1_VALUE > 500;

New:
ec0.s5.binaryOutput07:=ec0.s1.analogInput01 > 500;
```

Example of needed update of hardware links in motion configuration file:
```
Old:
epicsEnvSet("ECMC_EC_DRV_CONTROL",        "ec0.s8.STM_CONTROL.0")        # Ethercat entry for control 

New:
epicsEnvSet("ECMC_EC_DRV_CONTROL",        "ec0.s8.driveControl01.0")     # Ethercat entry for control 
```

### New Functionalities 6.3.3

Also update the motion copnfiguration files with the new functionalities in ecmc 6.3.3.

#### Drive and Encoder Alarms, Warning and reset linked to motor record

Since ecmc 6.3.3 the following can be linked to the motion axis:
* 3 drive hardware alarms
* 1 drive reset error bit
* 1 drive warning bit
* 3 encoder hardware alarms
* 1 encoder reset error bit
* 1 encoder warning bit
 
Alarms:

If any of the alarm bits is going high the axis will stop and an alarm message will be propagated to motor record (if used).

Reset:

The reset bit is linked to the motor record reset PV (a reset from motor reset pv will result in reset toggle for 1 scan).

Warning:

The warning bit will at the moment just result in a printout in the iocsh log. Several drives, like el7037, are in warning state when not enabled.

Variables:

In order to use the new alarm and reset functionality some new variables need to be set in the motion configuration files.

Example EL7037 and EL5002:
```
# Add to drive section (example of EL7037 drive):
epicsEnvSet("ECMC_EC_DRV_RESET",          "ec0.s8.driveControl01.1")      # Reset
epicsEnvSet("ECMC_EC_DRV_ALARM_0",        "ec0.s8.driveStatus01.3")       # Error
epicsEnvSet("ECMC_EC_DRV_ALARM_1",        "ec0.s8.driveStatus01.7")       # Stall
epicsEnvSet("ECMC_EC_DRV_ALARM_2",        "ec0.s8.driveStatus01.14")      # Sync error
epicsEnvSet("ECMC_EC_DRV_WARNING",        "ec0.s8.driveStatus01.2")       

# Add to encoder section (example of EWL5002 SSI encoder):
epicsEnvSet("ECMC_EC_ENC_RESET",          "")                             # Reset (no reset bit)
epicsEnvSet("ECMC_EC_ENC_ALARM_0",        "ec0.s3.encoderStatus01.0")     # Error 0: SSI input error
epicsEnvSet("ECMC_EC_ENC_ALARM_1",        "ec0.s3.encoderStatus01.1")     # Error 1: SSI frame error
epicsEnvSet("ECMC_EC_ENC_ALARM_2",        "ec0.s3.encoderStatus01.2")     # Error 2: Encoder power fail
epicsEnvSet("ECMC_EC_ENC_WARNING",        "")                             # Warning (no warning bit)
```
Note: that the above examples are for EL7037 and EL5002. For other drives and encoders other hardware links need to be added.

The bits can be linked to any ethercat entries.


# ECMC 6.3.3
* Block setEnable from motor record if ax<id>.blockcom==1
* Block mc_* plc functions if ax<id>.allowplccmd==0
* Allow plc:s to write to axis as default.
* Increase max allowed datastorage count to 32
* Increase max allowed plc count to 16
* Add alarm and reset links to axis encoder and drive object (that can be assigned with the "Cfg.LinkEcEntryToObject()"-command):
  
  - ax<id>.enc.reset
  - ax<id>.enc.alarm0
  - ax<id>.enc.alarm1
  - ax<id>.enc.alarm2
  - ax<id>.enc.warning
  - ax<id>.drv.reset
  - ax<id>.drv.alarm0
  - ax<id>.drv.alarm1
  - ax<id>.drv.alarm2
  - ax<id>.drv.warning

  The intention with these links is to link drive and encoder related errors and reset commads to interlock motion and display alarms in axis error field. For an EL7037 the following bits could be mapped:
  
  - ax<id>.drv.reset   to  ec<id>.s<id>.STM_CONTROL.1   // Reset bit in drive control word.
  - ax<id>.drv.alarm0  to  ec<id>.s<id>.STM_STATUS.3    // Error bit in drive status word.
  - ax<id>.drv.alarm1  to  ec<id>.s<id>.STM_STATUS.7   // Stall bit drive status word.
  - ax<id>.drv.alarm2  to  ec<id>.s<id>.STM_STATUS.14   // Sync error bit drive status word.  
  - ax<id>.drv.warning to  ec<id>.s<id>.STM_STATUS.2   // Warning bit drive status word.
  
  If the reset link is defined then this bit will be set for one cycle when issueing an error reset command.
  Note: Any of these new links can be left unused/blank.

* Add plc function mc_home_pos():
  Reference encoder to a position (same as mc_home but with an extra argument for position, so no need to set home position with ax<id>.enc.homepos). 

* Add plc function mc_move_ext_pos():
  Plc function will move axis to the current external plc setpoint. Intended to be used to move a slave axis to its start position before allowing external setpoints.

* Add variables:

  - ax<id>.enc.extactpos  (ro): Current external plc calculated actual position (ax<id>.enc.actpos can be used for writing).
  - ax<id>.traj.extsetpos (ro):  Current external plc calculated setpoint position(ax<id>.enc.setpos can be used for writing).

* Position setpoint is synchronized with actual position when axis is disabled. Setpoint is updated once at positive edge of enable command. Note: The position setpoint is synced with actual position before first enable.

# ECMC 6.3.2
* Add command to enable/disable motion functions (all are by default enabled):
```
ecmcConfigOrDie "Cfg.SetAxisEnableMotionFunctions(<axisid>,
                                                  <enable pos>,
                                                  <enable const velo>,
                                                  <enable home>)"
```
* ecmc-updated param changed to uint64 if asyn version >=4.37
* Fix printout of plugin plc functions info for funcs with more than 6 args.

# ECMC 6.3.1
* Add support for 64 bit integers (if ASYN version >= 4.37)
* Add plc function to push memmaps to epics on demand (used when T_SMP_MS=-1):
  ```
  ec_mm_push_asyn(<memmap id>)
  ```
* Add command to get memmap id from name: EcGetMemMapId(<memmap name>).
  Can be used to feed memmap ids into PLCs.
  ```
  ecmcConfig "EcGetMemMapId(ec0.s11.mm.CH1_ARRAY_IN)"
  epicsEnvSet(MM_CH_1_IN,${ECMC_CONFIG_RETURN_VAL})
  ```
* Add command to use CLOCK_REALTIME (instead of CLOCK_MONOTONIC which is default in ecmc):
```
Use CLOCK_REALTIME:
ecmcConfigOrDie "Cfg.EcUseClockRealtime(1)"
Use CLOCK_MONOTONIC:
ecmcConfigOrDie "Cfg.EcUseClockRealtime(0)"
```
* Allow up to 64 memmaps (before max 16)
* Add command to diable axis at reset:
```
Cfg.SetAxisDisableAtErrorReset(<axis id>, disable)
```

# ECMC 6.3.0
* Add axis control word and update axis status word (phasing out stream)
* Add ethercat summary status bit (asyn param ec<m-id>.ok). Forced update each cycle.
* Update domain status each cycle
* Use new motor record release (dependency on motor 7.0.4)
* Support for motor record RDBL
* Bug fix in relative motion (when using RDBL)

# ECMC 6.2.4
* Add support for drive CSP mode (Cyclic Sync. Position interface). CSP can be used by linking a ethercat entry to "ax<id>.drv.position" (and not linking an entry to "ax1.drv.velocity"):
```
# Setup CSP on axis 1:
ecmcConfigOrDie "Cfg.LinkEcEntryToObject(ec1.s3.SET_POSITION,"ax1.drv.position")"
ecmcConfigOrDie "Cfg.LinkEcEntryToObject("","ax1.drv.velocity")"
```
NOTE: The ecmc position control loop parameters will not have any effect in CSP mode (since position loop is distributed to the drive). Control parameters need to be set directly in the drive (by SDO):
```
# These commands will not have any effect in CSP mode (set to 0, or you will get a warning message):
ecmcConfigOrDie "Cfg.SetAxisCntrlKp(${ECMC_AXIS_NO},${ECMC_CNTRL_KP})"
ecmcConfigOrDie "Cfg.SetAxisCntrlKi(${ECMC_AXIS_NO},${ECMC_CNTRL_KI})"
ecmcConfigOrDie "Cfg.SetAxisCntrlKd(${ECMC_AXIS_NO},${ECMC_CNTRL_KD})"
ecmcConfigOrDie "Cfg.SetAxisCntrlKff(${ECMC_AXIS_NO},${ECMC_CNTRL_KFF})"
...
```
* Update to DS402 timeout unit to seconds (before it was cycles).
* Add possibility to verify actual ec slave revision vs config revision with "Cfg.EcSlaveVerify()" command.
  The slave revision number must be higher or equal (>=) compared to the config revision number in order to be approved.
  Note: Comparison is only made if the supplied config revision number >= 0.
  Note: "Cfg.EcSlaveVerify()" can still be used without revision number and then the revision check will not be performed.
* Add encoder position averaging lp-filter:
  * Cfg.SetAxisEncPosFilterSize(<axis_id>,<filter_size>)
  * Cfg.SetAxisEncPosFilterEnable(<axis_id>,<enable>)
* Plugin interface: Fix sampeltime unit to ms
* Add warnings for 64bit ethercat plc variables (might not be represented properly since all plc variables are doubles). A typical example would be a 64bit dc-timestamp.
* Add plc- functions
  * ds_append_to_ds()
  * ec_mm_append_ds()
* Minor fix of float and double ec entries
* Minor fix asynUint32Digital interface

# ECMC 6.2.3
* Add support for motor auto enable/disable
* Add plc functions ec_get_time_u32(), ec_get_time_l32().
* ecmcForLoop: iocsh command: Support decreasing iterations
* Fix moving bit in ecmcMotorRecordAxis::poll()

# ECMC 6.2.2
* Allow JVEL change while jogging
* Smoother trajectory at stopping (start stop seq. one cycle earlier than before to avoid small jerk at stop)
* Update to support autosave of motor position

# ECMC 6.2.1
* Add exprtk support for plc functions with strings as args  (need ess-exprtk 1.2.1)
* Add possibility to use plc-functions with strings as arguments in plugins
* Expose ecmc epics ioc state to plugins
* Add plugin for pvAccess in ecmc plc:s: https://github.com/anderssandstrom/e3-ecmcPlugin_Utils

# ECMC 6.2

### Add plugin support
ecmc plugins (shared libs) can be loaded into ecmc. Plugins can:
* Access ecmc data:
  * ethercat data
  * motion data
  * plc data
  * data storages
  * subscribe to data by callbacks
  * Add/register new asyn parameters for direct access over asyn
* Get callbacks:  
  * Each realtime loop  
  * When ecmc data updates
  * At plugin load
  * At plugin unload
  * At enter realtime
  * At exit realtime
* Implement custom ecmc plc functions
* Implement custom ecmc plc constants

A plugin can also access the ecmc api headers for direct access to most parts of ecmc.

Some plugin examples:
1. FFT plugin: https://github.com/anderssandstrom/e3-ecmcPlugin_FFT
2. Demo plugin: https://github.com/anderssandstrom/e3-ecmcPlugin_Advanced
3. WiringPi ecmc wrapper: https://github.com/anderssandstrom/e3-ecmcPlugin_RasPi

Plugins can be loaded by the ecmccfg command loadPlugin.cmd. Plugin configurations can be added in a configurations string.
Example:
```
#- Load plugin 0: Advanced
epicsEnvSet(ECMC_PLUGIN_FILNAME,"/epics/base-7.0.3.1/require/3.1.2/siteMods/ecmcPlugin_Advanced/master/lib/linux-arm/libecmcPlugin_Advanced.so")
epicsEnvSet(ECMC_PLUGIN_CONFIG,"DBG_PRINT=0;") # Only one option implemented in this plugin
${SCRIPTEXEC} ${ecmccfg_DIR}loadPlugin.cmd, "PLUGIN_ID=0,FILE=${ECMC_PLUGIN_FILNAME},CONFIG='${ECMC_PLUGIN_CONFIG}', REPORT=1"
epicsEnvUnset(ECMC_PLUGIN_FILNAME)
epicsEnvUnset(ECMC_PLUGIN_CONFIG)

```
### Allow running without EtherCAT hardware
Add possibility to run without attached ethercat hardware. Most functionalities are still available:
* PLC:s
* motion (most likely to use virtual axes, but also normal axis can be used).
* ..

See examples in ecmccfg.

Note: When running without ethercat hardware you should not execute the "Cfg.EcSetMaster()" command.

### Add iocsh command to exit
Add ecmcExit() to exit EPICS/ECMC (needed since the iocsh command "exit" just stops reading current "file"). 
Can be used for stopping execution when a configuration error occurs.

```
  Use "ecmcExit" to exit ecmc/EPICS.
  Use "ecmcExit -h | --help" to get help message.

```

### Add iocsh command to execute for loop
Useful for:
* Large systems with many similar sub systems
* Configuring hardware with many PDOs (oversampling)

```
"ecmcForLoop(<filename>, <macros>, <loopvar>, <from>, <to>, <step>)" to loop execution of file with a changing loop variable.
             <filename> : Filename to execute in for loop.
             <macros>   : Macros to feed to execution of file.
             <loopvar   : Environment variable to use as index in for loop.
             <from>     : <loopvar> start value.
             <to>       : <loopvar> end value.
             <step>     : Step to increase <loopvar> each loop cycle.

```
Example ("ECMC_LOOP_IDX" as loop variable):

```
ecmcForLoop(./loopStep.cmd,"",ECMC_LOOP_IDX,1,5,1)
ecmcEpicsEnvSetCalc("TESTING",1*10)
epicsEnvShow("TESTING")
TESTING=10
ecmcEpicsEnvSetCalc("TESTING",2*10)
epicsEnvShow("TESTING")
TESTING=20
ecmcEpicsEnvSetCalc("TESTING",3*10)
epicsEnvShow("TESTING")
TESTING=30
ecmcEpicsEnvSetCalc("TESTING",4*10)
epicsEnvShow("TESTING")
TESTING=40
ecmcEpicsEnvSetCalc("TESTING",5*10)
epicsEnvShow("TESTING")
TESTING=50

```
where "loopStep.cmd" file looks like this (note the use of "ECMC_LOOP_IDX"):
```
#- Commands to execute in each loop of example ecmcForLoop.script
ecmcEpicsEnvSetCalc("TESTING",${ECMC_LOOP_IDX}*10)
epicsEnvShow("TESTING")

```

### Add iocsh command to check if a file exist
Useful for checking that configuration files really exist and can be loaded.
```
ecmcFileExist(<filename>, <die>, <check EPICS dirs>, <dirs>)" to check if a file exists.
              <filename>          : Filename to check.
              <die>               : Exit EPICS if file not exist. Optional, defaults to 0.
              <check EPICS dirs>  : Look for files in EPICS_DB_INCLUDE_PATH dirs. Optional, defaults to 0.\n");
              <dirs>              : List of dirs to search for file in (separated with ':').
result will be stored in the EPICS environment variable "ECMC_FILE_EXIST_RETURN_VAL"
```
Example:
```
ecmcFileExist("file_exist.cfg")
epicsEnvShow(ECMC_FILE_EXIST_RETURN_VAL)
ECMC_FILE_EXIST_RETURN_VAL=1

ecmcFileExist("file_not_exist.cfg",1)
Error: File "file_not_exist.cfg" does not exist. ECMC shuts down.

ecmcFileExist("ecmcEK1100.substitutions",1,1)
epicsEnvShow(ECMC_FILE_EXIST_RETURN_VAL)
ECMC_FILE_EXIST_RETURN_VAL=1

ecmcFileExist("ecmcEK1100.substitutions",0,0,"/home/")
epicsEnvShow(ECMC_FILE_EXIST_RETURN_VAL)
ECMC_FILE_EXIST_RETURN_VAL=0

```

### Add new commands to set sample rate:

1. Preferred way. Write to the parameter "EC_RATE" of startup.cmd (unit of EC_RATE is [Hz]):

```
$(ECMCCFG_INIT)$(SCRIPTEXEC) ${ecmccfg_DIR}startup.cmd, "IOC=$(IOC),ECMC_VER=<ecmcVersion>,stream_VER=<stremVer>, EC_RATE=<rate>"
```

2. Issueing the command "ecmcConfigOrDie "Cfg.SetSampleRate(<sampleRate>)" where the unit of sampleRate is [Hz]:

```
ecmcConfigOrDie "Cfg.SetSampleRate(500)"
```
3. Issueing the command "ecmcConfigOrDie "Cfg.SetSampleTimeMs(<sampleTimeMs>)" where unit of sampleTime is [ms]:
```
ecmcConfigOrDie "Cfg.SetSampleTimeMs(2)"
```

Note: The commands "Cfg.SetSampleRate()" or "Cfg.SetSampleTimeMs()" needs to be executed before any ecmc configuration 
is performed but of course after the "require ecmc" statement. Therefore the parameter EC_RATE is the preferred way to handle changed sample rates.

Example and doc in: ecmccfg/examples/test/changeSampleRate/

### ecmcConfig(OrDie) result to epics environment variable

The return value from ecmcConfig(OrDie) is stored in the EPICS environment variable
"ECMC_CONFIG_RETURN_VAL". This value can be used to make som dynamic configuration.
All ASCII configuration commands for ecmcConfig(OrDie) can be used in the same way.

Example: Read firmware version of an EL7037 stepper drive
Note: SDO reads need to be before "SetAppMode(1)"
```
ecmcConfig "EcReadSdo(${ECMC_SLAVE_NUM},0x100a,0x0,2)"
epicsEnvShow(ECMC_CONFIG_RETURN_VAL)
ECMC_CONFIG_RETURN_VAL=14640

```
The variable "ECMC_CONFIG_RETURN_VAL" then can be used to set record fields, name or alias for instance.. 

Example: Read "ID" PDO from EK1101 (shown in detail in aliasRecordFromPdoData.script)
Note: PDO reads need to be after "SetAppMode(1)" since cyclic value
```
ecmcConfig "ReadEcEntryIDString(${ECMC_SLAVE_NUM},"ID")"
2020/02/28 08:58:03.771 1024
## This is the value of the EK1101 ID switch
epicsEnvShow(ECMC_CONFIG_RETURN_VAL)
ECMC_CONFIG_RETURN_VAL=1024
```

### Add "ecmcEpicsEnvSetCalcTernary()" 
Used for evaluating expressions and setting EPICS environment variables to different strings.
depending on if the expression evaluates to "true" or "false". Can be useful for:
* Choose different files to load like plc-files, axis configurations, db-files or..
* making conditional ecmc settings
* ...
  
``` 
ecmcEpicsEnvSetCalcTernary -h

 Test iocsh function "ecmcEpicsEnvSetCalcTernary()" t

        Use "ecmcEpicsEnvSetCalcTernary(<envVarName>,  <expression>, <trueString>, <falseString>)" to evaluate the expression and        assign the variable.
          <envVarName>  : EPICS environment variable name.
          <expression>  : Calculation expression (see exprTK for available functionality). Examples:
                          Simple expression:"5.5+${TEST_SCALE}*sin(${TEST_ANGLE}/10)".                          
                          Use of "RESULT" variable: "if(${TEST_VAL}>5){RESULT:=100;}else{RESULT:=200;};".
                          Strings are used within '<str>': "'test'='test'". Note: expression result must be numeric and 
                          not string (in this case expression result is 1 => <envVarName> will be set to <trueString>).
          <trueString>  : String to set <envVarName> if expression (or "RESULT") evaluates to true.
          <falseString> : String to set <envVarName> if expression (or "RESULT") evaluates to false.

```
Examples:
```
#### Simple true false
epicsEnvSet("VALUE",10)
# ecmcEpicsEnvSetCalcTernary("test_var", "${VALUE}+2+5/10","True","False")
ecmcEpicsEnvSetCalcTernary("test_var", "10+2+5/10","True","False")
epicsEnvShow("test_var")
test_var=True

### Can be used for choosing different files
# ecmcEpicsEnvSetCalcTernary("filename", "${VALUE}>20","./plc_fast.cfg","./plc_slow.cfg")
ecmcEpicsEnvSetCalcTernary("filename", "10>20","./plc_fast.cfg","./plc_slow.cfg")
epicsEnvShow("filename")
filename=./plc_slow.cfg

### Comparing strings 1 (simple):
# ecmcEpicsEnvSetCalcTernary("result", "'$(filename)'='./plc_slow.cfg'","equal","not_equal")
ecmcEpicsEnvSetCalcTernary("result", "'./plc_slow.cfg'='./plc_slow.cfg'","equal","not_equal")
epicsEnvShow("result")
result=equal

### Comparing strings 2 (with if-else):
# ecmcEpicsEnvSetCalcTernary("result", "if('$(filename)'='test') {RESULT:=1;}else{RESULT:=0;};","use_this_file.cfg","no_use_this_file.cfg")
ecmcEpicsEnvSetCalcTernary("result", "if('./plc_slow.cfg'='test') {RESULT:=1;}else{RESULT:=0;};","use_this_file.cfg","no_use_this_file.cfg")
epicsEnvShow("result")
result=no_use_this_file.cfg

```

### Add "ecmcEpicsEnvSetCalc()"
iocsh command for evaluating expressions and setting epics environment variables. Useful for calculating:
  * slave offsets
  * sdo/pdo addresses (also in hex)
  * scalings in motion
  * record fields
  * ...
``` 
ecmcEpicsEnvSetCalc -h

      "ecmcEpicsEnvSetCalc(<envVarName>,  <expression>, <format>)"
          <envVarName> : EPICS environment variable name.
          <expression> : Calculation expression (see exprTK for available functionality).
                         Simple expression:"5.5+${TEST_SCALE}*sin(${TEST_ANGLE}/10)".                          
                         Use of "RESULT" variable: "if(${TEST_VAL}>5){RESULT:=100;}else{RESULT:=200;};".
                         Strings are used within '<str>': "'test'='test'". Note: expression result must be numeric and 
                         not string (in this case expression result is 1 => <envVarName> will be set to "1").
          <format>     : Optional format string. Example "%lf", "%8.3lf", "%x", "%04d" or "%d", defaults to "%d".
                         Can contain text like "0x%x" or "Hex value is 0x60%x".
                         Must contain one numeric value where result of expression will be written.

       Restrictions:
         - Some flags and/or width/precision combinations might not be supported.
         - Hex numbers in the expression is not allowed (but hex as output by formating is OK).
         - Non floatingpoint values will be rounded to nearest int.
```
Examples:
```
#### Calculate addresses in HEX with specified width
# ecmcEpicsEnvSetCalc("test2", "$(test1)+1+2+3+4+5*10.1", "%03x")
ecmcEpicsEnvSetCalc("test2", "061+1+2+3+4+5*10.1", "%03x")
epicsEnvShow("test2")
test2=07a

#### Hex + text in format string
# ecmcEpicsEnvSetCalc("test2", "$(test1)+1+2+3+4+5*10.1", "This is the number: 0x%06x")
ecmcEpicsEnvSetCalc("test2", "061+1+2+3+4+5*10.1", "This is the number: 0x%06x")
epicsEnvShow("test2")
test2=This is the number: 0x00007a

#### Calculate scalings (floating point)
epicsEnvSet("IORange",32768)
# ecmcEpicsEnvSetCalc("scaling", "$(test1)/$(IORange)*10", "%lf")
ecmcEpicsEnvSetCalc("scaling", "061/32768*10", "%lf")
epicsEnvShow("scaling")
scaling=0.018616

#### Offset slave numbers (format defaults to "%d")
epicsEnvSet("ECMC_SLAVE_NUM",10)
epicsEnvSet("ECMC_SLAVE_NUM_OFFSET",25)
# ecmcEpicsEnvSetCalc("ECMC_SLAVE_NUM", "$(ECMC_SLAVE_NUM)+$(ECMC_SLAVE_NUM_OFFSET)")
ecmcEpicsEnvSetCalc("ECMC_SLAVE_NUM", "10+25")
epicsEnvShow("ECMC_SLAVE_NUM")
ECMC_SLAVE_NUM=35

#### Comparing strings 1 (use '<string>'):
epicsEnvSet("filename","ecmcEL3002.cmd")
# ecmcEpicsEnvSetCalc("result", "'$(filename)'='test.script'")
ecmcEpicsEnvSetCalc("result", "'ecmcEL3002.cmd'='test.script'")
epicsEnvShow("result")
result=0

#### Comparing strings 2 (if-else):
# ecmcEpicsEnvSetCalc("result", "if('$(filename)'='test.script') {RESULT:=1;}else{RESULT:=0;};")
ecmcEpicsEnvSetCalc("result", "if('ecmcEL3002.cmd'='test.script') {RESULT:=1;}else{RESULT:=0;};")
epicsEnvShow("result")
result=0

```
### Misc
* Add commands for SDO complete and buffer access:
 * "Cfg.EcAddSdoComplete()"
 * "Cfg.EcAddSdoBuffer()"
* Remove obsolete command "EcWriteSdoComplete()"
* Add command to set EtherCAT startup timeout: "Cfg.SetEcStartupTimeout(<time_seconds>)"

# ECMC 6.1

* Add custom motor record driver (asynMotor) in order to improve realtime performance
* New iocsh commands (same syntax as EthercatMC):

 ```sh
ecmcMotorRecordCreateController(portName,         // Asyn port name for asyn com with ecmcMotorRecord
                                 motorPortName,    // Not used. Kept to keep syntax same as EthercatMC
                                 numAxes,          // Not used. Kept to keep syntax same as EthercatMC
                                 movingPollPeriod, // Poll period when moving [ms]
                                 idlePollPeriod,   // Poll period when idle [ms]
                                 optionStr)        // Options (execute "ecmcMotorRecordCreateController" in iocsh to see available options)
```

```sh
ecmcMotorRecordCreateAxis(controllerPortName,     // Same as portName for controller
                          axisNo,                 // Axis index
                          axisFlags,              // Options mainly for powering axis.
                          axisOptionsStr)         // Options (execute "ecmcMotorRecordCreateAxis" in iocsh to see available options)

```
* Note: EthercatMC is still supported and can be used like before
    
# ECMC 6.0.2

* Add iocsh commands "ecmcGrepParam()" and "ecmcGrepRecord()"
    1. ecmcGrepParam(<pattern>):
       Lists information about all ecmc parameters which parameter name corresponds to pattern.
    2. ecmcGrepRecord(<pattern>):
       Lists information about all ecmc parameters which ecmc-record name corresponds to pattern.
* Add PLC expression as asyn param (to avoid stream device).
* Use epicsThreadCreate() for rt thread (ecmc thread now accessible through MCoreUtils module).
* Remove LOGINFO15 printouts. For printouts use PLC instead.
* Fix inconversion command FLOAT64TOINT32 cmd.
* Change naming of axis plc default parameters (Example: plcs.plc9.enable => plcs.ax1.plc.enable)
* ecmcAxisBase: Add trajsource, encsource  and plccmdallowed in axis status word.
* ecmcEcSlave: Only update ethercat entries that are in use (increase performance).
* Add functionality to latch limit switch.
  Motion will need to stop even if limit switch is just low for one cycle (bounce).
  For safety reasons, this is also the default behaviour in ecmc from now on.
  Before motion was allowed all the time when limits were OK (even after limit bounce).
    
  Two commands have been added for this functionallity:
    1. "Cfg.SetAxisMonLatchLimit(<axis_no>,<enable>)"
    2. "GetAxisMonLatchLimit(<axis_no>)"
    
  Currently it's a bit unclear how this will affect synchronized axes.
  If issues then the functionality can be disabled with:
  "Cfg.SetAxisMonLatchLimit(<axis_no>, 0)"

* Make cmd parser more effichent (runtime commands eval first).
* Change ecmc_rt thread default prio to from 60 to 72.
* Add access to memmap data in PLC:s (see below for added plc functions)
* Add definitions of EC datatypes to entries and memmaps: 
* ECMC repo. moved to https://github.com/epics-modules/ecmc
* ECMC tested with macros in plc code:
    * Same syntax as other iocsh macros (code parsed with msi)
    * Handled in ecmccfg loadPLCFile.cmd. 
    * Useful for writing generic code
* Tested with analog output oversampling cards (100kHz) (EL4732).
* Added PLC-functions:
    1. ec_wrt_bits(<val>,<val_to_write>,<start_bit>,<stop_bit>):
       Writes <val_to_write> to <start_bit>..<stop_bit> of <val>

    2. ec_chk_bits(<val>,<start_bit>,<stop_bit>):
       Returns value of bits in range <start_bit>..<stop_bit> of <val>

    3. ec_get_time():
       Returns current time in nanoseconds from (1 jan 2000)

    4. ec_mm_cp( <srcId>,<sdestId>) 
       Copy memmaps

    5. ec_get_mm_type( <srcId>);
       Return type of memmap

    6. ec_get_mm_data(<srcId>,<index>)
       Read data point from memmap

    7. ec_set_mm_data(<srcId>,<index>,<data>)
       Write data point to memmap

    8. ec_get_mm_size(<srcId>)
       Returns number of elements (of type "ec_get_mm_type()")in memmap with srcId. 
       If return value is less than zero it should be considered to be an error code.

    9. ec_get_time()
       Returns current time in nano seconds (from 1 Jan 2000, same as EtherCAT DC:s).
       If return value is less than zero it should be considered to be an error code.

    10. ec_err_rst():
        Reset ec li error code. 

    11. Fixed ec_print_hex() plc function.

# ECMC 6.0.1

* The functionalities of ecmctraining is now migrated to ecmccfg repo: 
    Main repo: https://github.com/paulscherrerinstitute/ecmccfg
    Local ESS fork: https://github.com/icshwi/ecmccfg (For E3, use https://github.com/icshwi/e3-ecmccfg)
    The preferred way to configure ecmc is by the use of ecmccfg instead of ecmctraining

* PLC: 
    1. Add ec_wrt_bit() command.
    2. Add ax<if>.allowplccmd variable to plcs.
    3. Allow write to ax<id>.traj.source and ax<id>.enc.source from plc.

* Add possibility to change polarity of switches
    1. "Cfg.SetAxisMonLimitBwdPolarity(<axis id>,<pol>)"
    2. "GetAxisMonLimitBwdPolarity(<axis id>)"
    3. "Cfg.SetAxisMonLimitFwdPolarity(<axis id>,<pol>)"
    4. "GetAxisMonLimitFwdPolarity(<axisid>)"
    5. "Cfg.SetAxisMonHomeSwitchPolarity(<axis id>,<pol>)"
    6. "GetAxisMonHomeSwitchPolarity(<axis id>)"
    7. "GetAxisMonExtHWInterlockPolarity(<axis id>)"
    
    * <axis id>   Id of axis
    * <pol>       Polarity of switch
        * 0 = NC (1=OK)
        * 1 = NO (0=OK)

    Note: Even if polarity of limit switches is set to NO, the internal representation
    for limit switch values will still be 1 = OK (which then corresponds to a 0 on the physical input).

* Add drvInfoString cmd :FLOAT64TOINT32:
    Possibility to convert ECMC float64 to int32. Useful for instance when writing to plc bit variables 
    from bo records

# ECMC 6.0.0

Version 6.0.0 is not completely backward compatible since some changes 
in command-set have been made.
Please use ecmctrainig version 6.0.0 for configuration

## Updates 

### General
* Remove ecmcAsynPortDriverAddParameter iocsh command
  Parameters are added automatically (when ethercat entries, axis objects, or .. are created/defined)
* Redefinition of asyn drvuser string: option1/option2/optionx/<variable name><read or write>
    * Options:
        * T_SMP_MS = <sample time>
            Possbility to define sample rate. If not, the default sample rate is used (defined by ecmcAsynPortDriverConfigure command)
        * TYPE     = <type>
            * asynInt32,
            * asynUInt32Digital,
            * asynFloat64,
            * asynInt8Array,
            * asynInt16Array,
            * asynInt32Array,
            * asynFloat32Array,
            * asynFloat64Array,            
        * CMD      = <cmd>
            * INT64TOFLOAT64:  Casts a INT64 in ecmc to float (only valid for TYPE=asynFloat64)
            * UINT64TOFLOAT64  Casts a unit64 in ecmc to float (only valid for TYPE=asynFloat64)
    * Variable name (use ecmcReport 2 or asynReport 3 to see available parameters):
        * ethercat data: ec<masterid>.s<slaveid>.<name> (name defined by Cfg.EcAddEntryComplete() command)
        * axis:          ax<axisid>.<name>  
        * data storage:  ds<id>.<name>
    * Read or write. Use "?" for read and "=" for write variables.
    * Examples:
        * "T_SMP_MS=100/TYPE=asynInt32/ec0.s1.CH1_VALUE?"
        * "TYPE=asynFloat64/ax1.setpos?"
        * "TYPE=asynFloat64/ax2.actpos?"
        * "TYPE=asynInt32/ec0.s2.STM_CONTROL="
        * "CMD=UINT64TOFLOAT64/T_SMP_MS=1000/TYPE=asynFloat64/ec0.s5.CH1_VALUE?"

* Add asynReport iocsh command:
    * asynReport 2: list all asyn parameters connected to records
    * asynReport 3: list all available parameters (that can be connected to records)
      NOTE: Also other asyn modules will display information when asynReport is executed.
      The motor record driver will output a lot of information which could lead to that
      it's hard to find the information. Therefore ecmcReport command was added (which
      just print out information from ecmc).

* Add ecmcReport iocsh command:
  Same as asynReport but only for ecmc (will not for instance list asynReport for motor record driver).

* Add ONE, ZERO entries for each slave with read and write access.
  This to allow more flexibility when linking values:
     ec<m-id>.s<s-id>.ONE  : 0xFFFFFFFF (a 32 bit register filled with 1)
     ec<m-id>.s<s-id>.ZERO : 0x0 (a 32 bit register filled with 0)    
     example: ec0.s23.ONE can be used.
     NOTE: The "ONE" and "ZERO" entries for slave -1 is still available for backward compatibility
     (ec<m-id>.s-1.ONE/ZERO)

* Add status word for objects as asyn parameters:
    * Ec           :  ec<m-id>.masterstatus
    * EcSlave      :  ec<m-id>.s<s-id>.slavestatus : 
        * bit 0      : online
        * bit 1      : operational
        * bit 2      : alstate.init
        * bit 3      : alstate.preop
        * bit 4      : alstate.safeop
        * bit5       : alstate.op
        * bit 16..32 : entrycounter
    * Axis         :  ax<axis id>.status
    * Data Storage : ds<id>.status

* Add support for modulo movement (both jog/constant velo and positioning):
    * Cfg.SetAxisModRange(<axis id>, <mod range>)":
      <mod range>: Encoder and Trajectory range will be within 0..<mod range>
    * Cfg.SetAxisModType(<axis id>, <mod type>)" For positioning
      <mod type>:   0 = Normal
                    1 = Always Fwd
                    2 = Always Bwd
                    3 = Closets way (minimize travel)
        
* Add time stamp in ECMC layer:
    * Time stamp source can be chosen by setting record TSE-field
        * TSE =  0 EPICS timestamp
        * TSE = -2 ECMC timestamp, 
* Update sample rates from skip cycles to rate in ms

* Remove command: Cfg.SetAxisGearRatio(). Obsolete, handled through axis plc instead.

* ecmcConfigOrDie: Add printout of command if fail (error)

* Add asyn parameter that updates when all other parameters have been updated: ecmc.updated of type asynInt32ArrayIn

* Update to new asynPortDriver constructor (to remove warning)

* Add command Cfg.EcSlaveVerify(). Check that a slave at a certain bus-position have the correct vendor-id and product-id.
  This command is added to all hardware snippets in ecmctraining to ensure that the slave is of correct type.
  
* Add range checks for ec-entry writes (based on bit length and signed vs unsigned)

* Add memory lock (memlockall) and allocation of stack memory (good for rt performance)

* Add license file

* Add basic implementation of a basic commissioning GUI (ecmccomgui). Currently in different repository:
  based on pyQT, pyEpics

* Add command that verifies a SDO entries value:
  Cfg.EcVerifySdo(uint16_t slave_position,
                  uint16_t sdo_index,
                  uint8_t sdo_subindex,
                  uint32_t verValue,
                  int byteSize)

* Add extra command for create an axis
  Cfg.CreateAxis(int axisIndex,
                 int axisType,  //Optional, defaults to normal axis
                 int drvType)   //optional, defaults to stepper axis 
    
* Remove Command Cfg.SetAxisDrvType(). Use Cfg.CreateAxis(<id>,<type>,<drvType>) instead

* Add command for remote access to iocsh over asynRecord: Cfg.IocshCmd=<cmd>

* Update of ds402 state machine.

* Add command to set velocity low pass filter size for encoder (actpos) and trajectory (setpos):
  Needed if resolution of encoder is low. Since the velocity is used for feed forward purpose. 
  Two cases:
    1. For internal source: 
      Cfg.SetAxisEncVelFilterSize(<axisId>,<filtersize>)"
    2. External velocity  (values from PLC code). 
       Cfg.SetAxisPLCEncVelFilterSize(<axisId>,<filtersize>)" (not used)
       Cfg.SetAxisPLCTrajVelFilterSize(<axisId>,<filtersize>)"
  Renamed commands:
    * Cfg.SetAxisEncExtVelFilterEnable()   -> Cfg.SetAxisPLCEncVelFilterEnable() (not used)
    * Cfg.SetAxisTrajExtVelFilterEnable()  -> Cfg.SetAxisPLCTrajVelFilterEnable()

* Replace axis command transform with axis dedicated PLC object (executed in sync before axis object), 
  in order to use same syntax as in rest of ECMC.
  Many new variables and functions can now be used in the axis sync PLC (same as "normal" PLC object)
  Currently the following indexes apply (not needed info if the Cfg.SetAxisPLC* commands are used):
    1. normal PLCs are in range 0..ECMC_MAX_PLCS-1
    2. Axis PLCs are in range ECMC_MAX_PLCS..(ECMC_MAX_PLCS + ECMC_MAX_AXES - 1) 

    * PLCs can set
        1. the current setpoint of an axis by writing to: ax<id>.traj.setpos. The axis will use this setpoint if trajectory source is set to PLC (formally called external)
        2. the current encoder actual position by writing to: ax<id>.enc.actpos. The axis will use this setpoint if encoder source is set to PLC (formally called external)
      All other PLC variables can be used in the axis plcs (see file plcSyntax.plc in ecmctraining)

    * Remove unused files (ecmcMasterSlave*, ecmcCommandTransform*)

    * Renamed commands
        * Cfg.GetAxisEnableCommandsTransform()     ->  Cfg.GetAxisPLCEnable()          
          Check if Axis PLC is enabled.

        * Cfg.SetAxisEnableCommandsTransform()     ->  Cfg.SetAxisPLCEnable()
          Enable axis PLC (the plc will execute only if enabled

        * Cfg.GetAxisTransformCommandExpr()        ->  Cfg.GetAxisPLCExpr()  
          Read current PLC code for axis PLC.

        * Cfg.SetAxisTransformCommandExpr()        ->  Cfg.SetAxisPLCExpr()   
          Write PLC code for axis PLC.

        * Cfg.GetAxisEnableCommandsFromOtherAxis() ->  Cfg.GetAxisAllowCommandsFromPLC()
          Check if axis allows commands/writes from any PLC.

        * Cfg.SetAxisEnableCommandsFromOtherAxis() ->  Cfg.SetAxisAllowCommandsFromPLC()
          Allow commands (writes) from any PLC object (includig axis PLC)

    * New commands
        * Cfg.AppendAxisPLCExpr(<axis id>, <code string>)
          Append a line of code to a Axis PLC
  
        * Cfg.LoadAxisPLCExpr(<axis id>, <filename>) 
          Load a file with code to a Axis PLC

* Add plc functions for average, min and max of a data storage:
    * ds_get_avg(<ds id>) : Get average (Useful as lowpass filter)
    * ds_get_min(<ds id>) : Get minimum
    * ds_get_max(<ds id>) : Get maximum
  All three functions only use the data that has been written to the storage (not the empty/free space). 
  
* Add interlock variables in PLC : 
    * axis<id>.mon.ilockbwd : allow motion in backward dir (stop if set to 0) 
    * axis<id>.mon.ilockfwd : allow motion in forward dir (stop if set to 0)

* SetAppMode(1) compiles all PLC:s. If new PLC code is added at later stage then it needs to be compiled by:
    * Cfg.CompilePLC(<plcIndex>)
    * Cfg.CompileAxisPLC(<axisIndex>)

## Migration  guide (5.x.x to 6.0.0)

Use ecmctraining 6.0.0 for all new projects

Changes:

* init snippet:
    * Added variable to select time stamp source (ECMC_TIME_SOURCE):
        * ECMC_TIME_SOURCE = -2 for time stamp in ECMC (default). 
        * ECMC_TIME_SOURCE = 0 for time stamp in EPICS
    * TODO: Set ECMC_TIME_SOURCE if timestamp source is important

* ecmc_axis snippet:
    * TODO: Modulo support. Add below lines to all axes_* files (general section):
        * epicsEnvSet("ECMC_MOD_RANGE" ,"0") # Modulo range (traj setpoints and encoder values will be in range 0..ECMC_MOD_RANGE)
        * epicsEnvSet("ECMC_MOD_TYPE","0") # For positioning and MOD_RANGE>0: 0 = Normal, 1 = Always Fwd, 2 = Always Bwd, 3 = Closest Distance

    * Cfg.SetAxisDrvType() command is obsolete:
        * "Cfg.CreateAxis(${ECMC_AXIS_NO},1,${ECMC_DRV_TYPE})" is used instead of "Cfg.CreateDefaultAxis(${ECMC_AXIS_NO})" and "Cfg.SetAxisDrvType(${ECMC_AXIS_NO},${ECMC_DRV_TYPE})".
        * TODO: No change needed (use ecmc_axis v6.0.0)    

* ecmc_sync_axis:
    * Command transform object have been replaced with a PLC for each axis. Therefore all commands and syntax related to synchronization have been changed. See above for more info.
    * TODO: Convert sync expressions to new standard. See examples https://bitbucket.org/europeanspallationsource/ecmctraining/src/master/startup/ecmcProject_MCU1021_exampleMasterSlave/axis_2_sync

* ethercat hardware snippets:
    * Have been renamed to allow easier use of macros. All snippest follow the standard ecmc<slave name>. example ecmcEL2004    
    (before ecmcEL2004-digitalOutput)
    * Each slave have a dedicated substitution file and some a dedicated template file.
    * General slave database entries are "loaded" via substitution file
    * Added "Cfg.EcSlaveVerify(0,${ECMC_EC_SLAVE_NUM},${ECMC_EC_VENDOR_ID},${ECMC_EC_PRODUCT_ID})" to ensure that correct slave is on correct bus position. If wrong type of slave an error will be returned and ECMC will die (since ecmcConfigOrDie is used).
    * ecmcAsynPortDriverAddParameter iocsh command have been removed from all "ecmc<slave name>-records" files
      Asyn links are instead automatically linked through asynportdriver::drvusercreate and addressed through the drvInfo string.
      See above in this doc for definition/syntax of drvInfo string in. Use "ecmcReport 3" or "asynReport 3" to see accessible parameters (see also ecmctraining 6.0.0). As long as you use the ecmctraining v6.0.0  snippets and database files this will not be an issue.
    * TODO: Use new hardware snippets.

* Startup files:
    * Sample time of records are defined by ECMC_SAMPLE_RATE_MS (now in milli seconds).
    * TODO: Change ECMC_ASYN_SKIP_CYCLES to ECMC_SAMPLE_RATE_MS.

* OPI: Have been updated to fit new records.
    * TODO: Nothing

* PLC:
    * Remove Cfg.CompilePLC(<plcindex>). The compile is done automatically during validation at transition to runtime (SetAppMode()).
    * Allow load of new expression while "old" compiled are executing at runtime. Switch to new expression with Cfg.CompilePLC() or Cfg.CompileAxisPLC().

# Todo
* Add PID controller in PLC lib
* Consider change error handling system to exception based (try catch)
* Clean up in axis sub objects:
    * emcmMonitor:  Add verify setpoint function (mostly rename)
    * ecmcTrajectory: Make more independent of other code
* Implementation of robot and hexapod kinematics? How to do best possible?
* Make possible to add ethercat hardware on the fly (hard, seems EPICS do not support dynamic load of records)
* Only stop motion when the slaves used by axis are in error state or not reachable.
* Test EtherCAT redundancy
* Add possibility to link axis functionality to plcs (right now for instance a limit needs to be an EtherCAT entry).
