# ecmc

[![Hardware-free tests](https://github.com/anderssandstrom/ecmc/actions/workflows/hardware-free-tests.yml/badge.svg?branch=v11.2.4_RC1)](https://github.com/anderssandstrom/ecmc/actions/workflows/hardware-free-tests.yml?query=branch%3Av11.2.4_RC1)

EPICS-based realtime motion control and data acquisition for EtherCAT systems,
combining motion, PLC logic, I/O and extensible realtime control in one IOC.

## Main capabilities

### Motion control

- Stepper, servo, pulse-direction and analog drives; physical and virtual axes.
- Absolute, relative and velocity moves, homing, modulo motion and EPICS motor records.
- Trapezoidal and jerk-limited (Ruckig) trajectories, multi-axis PVT profiles,
  buffered trajectories and external setpoints.
- Coordinated motion, master/slave synchronization and PLC-based kinematics.
- Position compare, touch probes, motion interlocks and startup coordination.
- Experimental [motion sequencer](devEcmcSup/sequence/MOTION_SEQUENCE.md).

### Realtime control and EtherCAT

- EtherCAT integration using the open EtherLab master, including distributed clocks.
- Configurable cyclic PLC tasks: up to 32 standalone PLCs plus axis-specific PLCs.
- PLC access to motion, I/O, data storage, lookup tables and plugin functions.
- C/C++ realtime logic modules with EPICS exports.
- Per-axis startup readiness and motor-record restoration; fault handling and motion cancellation.

### Diagnostics and acquisition

- Thread timing, EtherCAT health and optional PLC, plugin and asyn profiling
  through the non-RT diagnostic port `ecmcRTLog`.
- Optional workload-balanced scalar publication and startup-only asyn groups,
  without changing the EtherCAT cycle or configured sampling intervals.
  Staggering is disabled by default in matching ecmccfg.
- On-demand PLC metadata and scalar snapshots, with opt-in online variable writes.
- High-rate acquisition with supported EtherCAT terminals and the DAQ plugin.
- [Fast sampler](docs/fast-sampler.md): synchronous sampling of up to 32 scalar
  channels with continuous block streaming via the independent `ecmcSampler`
  port, configurable rates and dropped-block diagnostics.

See [release notes](RELEASE.md), [PLC diagnostics](documentation/plc-metadata-diagnostics.md)
and [startup gate](documentation/ioc-startup-gate.md) for details and compatibility.

## Getting started

For a normal IOC, use compatible versions of:

| Module | Purpose |
| --- | --- |
| **ecmc** | Realtime motion, PLC and EtherCAT engine |
| [ecmccfg](https://github.com/paulscherrerinstitute/ecmccfg) | Hardware configuration, YAML, EPICS records, panels and examples |
| [ecmccomp](https://github.com/paulscherrerinstitute/ecmccomp) | Optional reusable motor and encoder configurations |

Start with the [PSI best-practice examples](https://github.com/paulscherrerinstitute/ecmccfg/tree/master/examples/PSI/best_practice)
and the [configuration manual](https://paulscherrerinstitute.github.io/ecmccfg/manual/).
For an IOC without PSI `require` or EtherCAT hardware, see the
[masterless PLC example](ecmcExampleTop/README.md).

### Build

Requirements: EPICS Base, asyn, motor, exprtkSupport, EtherLab user library
and Ruckig. Realtime Linux is recommended for hardware operation.

From the repository root, initialize submodules:

```sh
git submodule update --init --reference ./
```

Configure external module paths in [configure/RELEASE](configure/RELEASE)
or a local override such as `configure/RELEASE.local`, then run:

```sh
make
```

The standard EPICS build produces the support library and example IOC.
Site-specific library paths and PSI/ESS e3 packaging may differ.

### Configuration

ECMC is configured through IOC shell and ECMC ASCII commands.
Common entry points are `ecmcAsynPortDriverConfigure`, `ecmcConfigOrDie`,
`ecmcConfig`, `ecmcReport`, `ecmcAsynReport` and `asynReport`.
Use ecmccfg for hardware, axis and PLC configuration rather than writing
all low-level commands manually.

## Plugins and C++ logic

Optional startup-loaded plugins extend ECMC:

| Plugin | Function |
| --- | --- |
| [grbl](https://github.com/anderssandstrom/ecmc_plugin_grbl) | CNC G-code |
| [DAQ](https://github.com/paulscherrerinstitute/ecmc_plugin_daq) | Data acquisition |
| [Safety](https://github.com/paulscherrerinstitute/ecmc_plugin_safety) | Safety-related motion functions (not safety rated) |
| [FFT](https://github.com/paulscherrerinstitute/ecmc_plugin_fft) | Fourier transforms |
| [SocketCAN](https://github.com/anderssandstrom/e3-ecmc_plugin_socketcan) | CAN and reduced CANopen |
| [Scope](https://github.com/anderssandstrom/e3-ecmc_plugin_scope) | EtherCAT DC slave scope |
| [PVA](https://github.com/anderssandstrom/e3-ecmc_plugin_pva) | PLC PVA support |
| [Raspberry Pi](https://github.com/anderssandstrom/e3-ecmc_plugin_raspi) | wiringPi |

The separate [C++ logic interface](devEcmcSup/logic/) supports cyclic modules
with dedicated asyn ports, EPICS exports, motion/control helpers, timers,
filters, triggered traces and retained values. It does not replace the
classic plugin ABI. Use compatible module versions.

- [C++ helper reference](devEcmcSup/logic/CPP_LOGIC_HELPERS.md)
- [Starter example](devEcmcSup/logic/examples/cpp_logic_starter)
- [All C++ logic examples](devEcmcSup/logic/examples/README.md)
- [EPICS substitutions generator](tools/ecmcCppLogicSubstGen.py)

## Simulation and testing

The [memory simulation backend](documentation/simulation-io.md) supports
testing IOC configurations without physical EtherCAT hardware. Python plant
models and live simulation/hardware integration suites are maintained in
[ecmccfg](https://github.com/paulscherrerinstitute/ecmccfg);
see [simulation tools](tools/simulation/README.md) and
[integration test locations](tests/integration/README.md).

Run hardware-free regression tests from the repository root:

```sh
git submodule update --init -- exprtkSupport
python3 tests/run_tests.py
```

GitHub Actions runs GCC and Clang in strict mode (no skipped tests).
See [test requirements and coverage](tests/README.md) and
the [offline PLC test tool](tools/plc-test/README.md).

An offline ten-axis comparative benchmark is also available:

```sh
python3 tests/benchmark_typical_motion.py
```

Offline tests and benchmarks do not establish live IOC timing or hardware qualification.

## Documentation and support

- [Configuration manual](https://paulscherrerinstitute.github.io/ecmccfg/manual/)
- [Release notes and compatibility changes](RELEASE.md)
- [Core source](devEcmcSup/) and [technical documentation](documentation/)
- [Hardware definitions](https://github.com/paulscherrerinstitute/ecmccfg/tree/master/hardware)
- [Issues](https://github.com/epics-modules/ecmc/issues)

ECMC and ecmcMotorRecord model 3: Anders Sandstrom (anders.sandstroem@psi.ch).
Motor record: Torsten Bogershausen (torsten.bogershausen@esss.se).
