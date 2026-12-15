# ecmc

[![Hardware-free tests (v11.2.4_RC1)](https://github.com/anderssandstrom/ecmc/actions/workflows/hardware-free-tests.yml/badge.svg?branch=v11.2.4_RC1)](https://github.com/anderssandstrom/ecmc/actions/workflows/hardware-free-tests.yml?query=branch%3Av11.2.4_RC1)

`ecmc` is an EPICS-based motion control and data acquisition module for EtherCAT systems.
It combines axis control, realtime PLC logic, data acquisition, and runtime extensions in one IOC-oriented package.

This repository contains the core `ecmc` module, example IOC files, and the EPICS build integration needed to build it into an IOC application.

## What ecmc provides

- Motion control for stepper, servo, pulse-direction, and analog drives
- EtherCAT integration based on the open Etherlab master
- Realtime PLC tasks with expression-based logic and access to motion and I/O data
- Built-in trajectory generators, including trapezoidal and jerk-limited motion
- Custom motion through PLC expressions or buffered position arrays
- EPICS motor record integration
- Runtime plugin support for optional functionality such as CNC, DAQ, FFT, CAN, and safety-related extensions

## Main capabilities

### Motion control

- Absolute positioning
- Relative positioning
- Constant-velocity motion
- Homing with multiple reference sequences
- Virtual and physical axes
- Modulo motion
- Synchronization and phasing through expressions
- Motion interlocks, including following error, speed limits, EtherCAT I/O, and bus health

### Trajectories

- Trapezoidal trajectory generation
- Jerk-limited trajectory generation based on `ruckig`
- Custom trajectories calculated in `ecmc` PLC logic
- Buffered trajectories from data storage objects
- Multi-axis position-velocity-time (PVT) profiles through the EPICS profile interface
- External trajectory setpoints from PLC logic or other runtime producers
- Coordinated axis motion and master/slave relationships

An optional, experimental [motion sequencer](devEcmcSup/sequence/MOTION_SEQUENCE.md)
supports runtime-editable sequences of motion commands, conditions and triggers.

### Realtime PLC and control

- Expression-based PLC tasks running at configurable sample intervals
- Up to 32 standalone PLCs, plus axis-specific PLCs
- Access to motion, EtherCAT I/O, data storage, lookup tables and PLC variables
- PLC motion commands for axis control and coordinated motion
- Custom C/C++ logic modules and plugin functions
- On-demand PLC source, variable metadata and paged scalar-value snapshots
- Optional one-shot online writes to validated PLC scalar variables

Online PLC write requests are disabled by default and require startup
configuration (`Cfg.SetOnlinePlcWrites(1)`, or `PLC_WRITE=1` in matching
ecmccfg). Existing configured PLC variable PVs are unaffected.
See [PLC diagnostics](documentation/plc-metadata-diagnostics.md) and
[the offline PLC test tool](tools/plc-test/README.md).

### Realtime performance and diagnostics

The cyclic EtherCAT and motion execution path is separated from selected
diagnostic and waveform publication tasks. The `ecmcRTLog` asyn port
publishes thread timing and other diagnostics outside the main cyclic thread.

- Thread latency, period, execution and send timing statistics
- Optional PLC, classic plugin and asyn publication profiling
- EtherCAT slave/domain health and axis status diagnostics
- Configurable staggering of periodic axis and slave scalar publication
  (`off`, `id-based` or workload-aware `balanced`)
- Startup-only asyn groups for objects requiring a shared publication phase
  at the same sampling interval

Staggering changes publication phases, not the EtherCAT cycle frequency or
configured scalar sampling intervals. With matching ecmccfg, select
`ASYN_STAGGER=balanced` to enable workload balancing and `ASYN_GROUP` to
coordinate publication phases. Matching ecmccfg defaults staggering to off.
Use `ecmcReport(0)` for the applied mode and `ecmcReport(1)` or
`ecmcGrepParam` for parameter groups and phase offsets.

Optional profiling should be enabled only as needed. Classic plugin profiling
is separate from the dedicated safety plugin's diagnostics. See
[release notes](RELEASE.md) for configuration details and compatibility notes,
including the migration of selected diagnostic parameters to `ecmcRTLog`.

### Data acquisition

- High-rate acquisition with suitable EtherCAT terminals and the DAQ plugin
- Realtime scalar acquisition from axis, PLC and physical EtherCAT sources
- Finite captures and continuous block streaming on the independent
  `ecmcSampler` asyn port
- Up to 32 sampler channels with a configurable cycle divisor
- Finite captures up to 65,536 samples per channel and 600 seconds
- Continuous streaming with configurable publication rate, block sequence
  and dropped-block diagnostics

Sampling runs at a defined point in the realtime cycle, after the safety
plugin; waveform publication and capture control run outside the cyclic
thread. The sampler is distinct from terminal oversampling and does not
increase the underlying source's update rate.
See [sampler details](docs/fast-sampler.md) and [release notes](RELEASE.md).

### Startup and motion lifecycle

The startup gate coordinates bus readiness, IOC initialization, PLC startup
and motor-record restoration. Ordinary PLCs, plugins and C++ logic can start
after common startup stabilization independently of native-axis startup and
axis faults. Motion remains subject to axis readiness and startup holds.

Motion cancellation clears pending auto-enable starts; PVT profile failures
are propagated and participating axes are stopped through the abort path.
See [IOC startup gate](documentation/ioc-startup-gate.md),
[motor-record startup restore](documentation/motor-record-startup-restore.md)
and [release notes](RELEASE.md).

### Simulation

ECMC supports simulated EtherCAT I/O and virtual axes for testing IOC
configuration and motion behavior without physical hardware. The companion
Python simulation tools, mechanical plant and live IOC test configurations
are maintained in ecmccfg.

See [simulation I/O](documentation/simulation-io.md),
[EtherCAT simulation boundary](documentation/ethercat-simulation-boundary.md)
and [simulation tools](tools/simulation/README.md).

## Repository layout

- `devEcmcSup/`: core `ecmc` library sources
- `devEcmcSup/logic/`: additive `cpp_logic` interface, helper headers, and examples
- `ecmcExampleTop/`: example IOC application and boot files
- `configure/`: EPICS build configuration
- `documentation/`: Doxygen configuration and generated-documentation inputs
- `tools/`: helper scripts and utilities
- `docs/`: feature documentation
- `tests/`: hardware-free regression tests and offline benchmarks
- [`RELEASE.md`](RELEASE.md): release notes and compatibility information

## Requirements

`ecmc` is intended for EPICS environments with EtherCAT and realtime support.

### Runtime environment

- EPICS Base
- Linux system with realtime support recommended
- Etherlab EtherCAT master
- IOC shell-based configuration workflow

### Build dependencies

- `EPICS_BASE`
- `asyn`
- `motor`
- `exprtkSupport`
- Etherlab user library
- `ruckig`

### Configuration tooling

- `ecmccfg`

The easiest way to configure a working system is through the scripts and examples in:

https://github.com/paulscherrerinstitute/ecmccfg

### Optional modules

- `ecmccomp`

## Build

Initialize submodules first:

```sh
git submodule update --init --reference ./
```

Set external module paths in [configure/RELEASE](configure/RELEASE) or a local override file such as `configure/RELEASE.local`.
The sample files in this repository show the expected EPICS module layout.

Build the module from the repository root:

```sh
make
```

This builds the support library, example IOC application, and boot files through the standard EPICS build system.

## Quick start

For a real system, start with `ecmccfg` examples rather than building a full configuration manually.

Typical workflow:

1. Build `ecmc` and verify that your external module paths are correct.
2. Use `ecmccfg` to generate or reuse startup scripts for your hardware.
3. Create an IOC and configure an `ecmc` application with `ecmcAsynPortDriverConfigure`.
4. Load EtherCAT, axis, and PLC configuration through `ecmcConfigOrDie` or `ecmcConfig`.
5. Start the IOC and verify axis and EtherCAT status from EPICS.

For a classic IOC without PSI `require`, see the
[masterless PLC example](ecmcExampleTop/README.md). It includes build/startup
instructions and local counter/hold PVs and needs no EtherCAT hardware.

## Configuration model

`ecmc` is configured primarily through EPICS IOC shell commands and `ecmc` ASCII commands.

### IOC shell entry points

- `ecmcAsynPortDriverConfigure(<portName>,<paramTableSize>,<prio>,<disableAutoConnect>,<defaultSampleRateMS>)`
- `ecmcConfigOrDie "<ecmc ASCII command>"`
- `ecmcConfig "<ecmc ASCII command>"`
- `ecmcReport <detail>`
- `asynReport <detail>`

### Common configuration areas

- Axis creation and controller setup
- EtherCAT bus, PDO, and SDO configuration
- PLC creation and PLC file loading
- Plugin loading

Examples:

```iocsh
ecmcConfigOrDie "Cfg.CreateAxis(<axisid>,1,<type>)"
ecmcConfigOrDie "Cfg.EcAddEntryComplete(<slaveid>,<vendorid>,<productid>,<dir>,<smid>,<pdoid>,<entryid>,<entrysubid>,<bits>,<name>)"
ecmcConfigOrDie "Cfg.EcAddEntryAlias(<slaveid>,<name>,<alias>)"
ecmcConfigOrDie "Cfg.EcAddEntryAlias(ec0.s<slaveid>.<name>,<alias>)"
ecmcConfigOrDie "Cfg.CreatePLC(<plcid>,<sample rate ms>)"
ecmcConfigOrDie "Cfg.LoadPLCFile(<plcid>,<filename>)"
ecmcConfigOrDie "Cfg.AppendPLCExpr(<plcid>)=ax1.enc.homepos:=25#"
```

## Plugins and extensions

Optional plugins can be loaded at startup to extend `ecmc` with extra functionality.

Current plugin examples:

- CNC G-code support by grbl: https://github.com/anderssandstrom/ecmc_plugin_grbl
- SocketCAN support, including reduced CANopen support: https://github.com/anderssandstrom/e3-ecmc_plugin_socketcan
- FFT support by kissfft: https://github.com/paulscherrerinstitute/ecmc_plugin_fft
- Raspberry Pi wiringPi support: https://github.com/anderssandstrom/e3-ecmc_plugin_raspi
- PVA support from `ecmc-plc`: https://github.com/anderssandstrom/e3-ecmc_plugin_pva
- Scope plugin for EtherCAT DC slaves: https://github.com/anderssandstrom/e3-ecmc_plugin_scope
- DAQ plugin: https://github.com/paulscherrerinstitute/ecmc_plugin_daq
- Safety-related motion functions: https://github.com/paulscherrerinstitute/ecmc_plugin_safety

Plugin availability and compatibility depend on the installed module versions.

`ecmc` also contains an additive `cpp_logic` C/C++ interface under
[devEcmcSup/logic/](devEcmcSup/logic/) that is separate from the original
plugin ABI and intended for small cyclic logic modules.

The `cpp_logic` area also includes helper headers for common patterns:

- [`ecmcCppLogic.hpp`](devEcmcSup/logic/ecmcCppLogic.hpp): bindings, exports, host services, and loader glue
- [`ecmcCppMotion.hpp`](devEcmcSup/logic/ecmcCppMotion.hpp): `MC_*` style C++ wrappers on top of the existing `ecmc` motion API
- [`ecmcCppControl.hpp`](devEcmcSup/logic/ecmcCppControl.hpp): control helpers such as `ecmcCpp::Pid`
- [`ecmcCppUtils.hpp`](devEcmcSup/logic/ecmcCppUtils.hpp): utility helpers such as edge triggers, `TON`/`TOF`/`TP` style timers, latches, blink/state helpers, filtering, moving averages, min/max hold, and EtherCAT status wrappers
- [`ecmcCppTrace.hpp`](devEcmcSup/logic/ecmcCppTrace.hpp): reusable fixed-capacity triggered trace helper for waveform-style exports
- [`ecmcCppPersist.hpp`](devEcmcSup/logic/ecmcCppPersist.hpp): retained-value helper for infrequent load/save of trivially copyable values
- [`CPP_LOGIC_HELPERS.md`](devEcmcSup/logic/CPP_LOGIC_HELPERS.md): compact helper reference for the C++ logic headers
- [`devEcmcSup/logic/examples/cpp_logic_starter`](devEcmcSup/logic/examples/cpp_logic_starter): smallest practical starter example for a new `cpp_logic` shared library

`cpp_logic` logic classes derive from `ecmcCpp::LogicBase` and may override:

- `enterRealtime()` for one-time startup actions when RT begins
- `run()` for cyclic logic
- `exitRealtime()` for one-time cleanup when RT stops

That is the preferred place for non-cyclic work such as retained-value startup
restore, instead of doing file I/O from the cyclic `run()` path.

`cpp_logic` modules can be loaded directly in `ecmc` with:

```iocsh
ecmcConfigOrDie "Cfg.LoadCppLogic(0,/path/to/cpp_logic.so)"
ecmcConfigOrDie "Cfg.LoadCppLogic(0,/path/to/cpp_logic.so,asyn_port=MY_PORT;sample_rate_ms=2;update_rate_ms=20)"
```

For normal IOC usage, the recommended entry point is the companion IOC shell
wrapper in `ecmccfg`:

```iocsh
iocshLoad("$(ecmccfg_DIR)loadCppLogic.cmd",
          "LOGIC_ID=0,FILE=/path/to/cpp_logic.so,ASYN_PORT=MY_PORT")
```

`ASYN_PORT=MY_PORT` creates the asyn port `CPP.MY_PORT`. An already-prefixed
value such as `ASYN_PORT=CPP.MY_PORT` is accepted unchanged. If `ASYN_PORT` is
omitted or empty, the port remains `CPP.LOGIC<LOGIC_ID>`.

That wrapper loads the built-in `cpp_logic` control/status PVs by default.
Custom `epics.*` substitutions can be enabled separately with
`LOAD_APP_PVS=1,EPICS_SUBST=...`.

Each loaded `cpp_logic` instance gets its own dedicated asyn port. Both the
built-in runtime PVs and all user-defined `epics.*` exports are published on
that port.

`cpp_logic` also supports an optional free-form `MACROS` text string from the
IOC startup path. That text is available to user code through
`ecmcCpp::getMacrosString()` and is intended for small logic-specific
configuration parsed by the constructor or other one-time lifecycle code.

That script is intended to load the built-in core substitutions from:

- `../ecmccfg/db/generic/ecmcCppLogicCore.substitutions`

For `cpp_logic` EPICS exports there is also an offline substitutions generator:

- [`tools/ecmcCppLogicSubstGen.py`](tools/ecmcCppLogicSubstGen.py)

It can inspect a compiled C++ logic shared library through
`ecmc_cpp_logic_get_api()` and generate substitutions for the variables
declared through the `cpp_logic` `epics` export builder. Load the generic core
substitutions and the generated custom substitutions on the same `cpp_logic`
asyn port.

## Regression tests and performance benchmarks

Run the hardware-free regression suite from the repository root:

```sh
git submodule update --init -- exprtkSupport
python3 tests/run_tests.py
```

The suite exercises motion lifecycle, homing, drive/encoder behavior, PLC
execution, simulation, EtherCAT diagnostics, asyn publication, sampler
transport and startup handling without a physical EtherCAT bus.
GitHub Actions runs GCC and Clang with `--strict` (no skipped tests) and
a pinned ESS motor source checkout for the motor-dependent checks.
See [test requirements and coverage](tests/README.md).

A comparative offline ten-axis motion benchmark is available:

```sh
python3 tests/benchmark_typical_motion.py --baseline <git-ref> --candidate HEAD
```

The benchmark compares selected execution paths; it does not measure
end-to-end IOC realtime latency or provide a hardware qualification result.
See the [RT benchmark workflow](.github/workflows/rt-benchmark.yml).

Live IOC simulation and hardware integration tests are maintained in
[ecmccfg](https://github.com/paulscherrerinstitute/ecmccfg), separately from
hardware-free CI. See [integration test migration notes](tests/integration/README.md)
for the current location of the slit test suite.

## Documentation and examples

- [Release notes and compatibility changes](RELEASE.md)
- [Hardware-free regression tests](tests/README.md)
- [Fast sampler](docs/fast-sampler.md)
- [C++ logic examples](devEcmcSup/logic/examples/README.md)
- [IOC startup and diagnostics](documentation/ioc-startup-gate.md)

- Manual: https://paulscherrerinstitute.github.io/ecmccfg/manual/
- Configuration examples: https://github.com/paulscherrerinstitute/ecmccfg/tree/master/examples/PSI/best_practice
- Hardware definitions: https://github.com/paulscherrerinstitute/ecmccfg/tree/master/hardware

## Environment notes

`ecmc` works best in environments that already follow the PSI or ESS `e3` style of EPICS deployment and use a realtime Linux setup.
The exact external module paths and EtherCAT user-library paths depend on your site packaging and target platform.

## Support

- Issues: https://github.com/epics-modules/ecmc/issues
- `ecmc`: Anders Sandstrom, anders.sandstroem@psi.ch
- Motor record: Torsten Bogershausen, torsten.bogershausen@esss.se
- `ecmcMotorRecord` model 3 driver: Anders Sandstrom, anders.sandstroem@psi.ch
