# Fast sampler

ECMC provides synchronous scalar sampling on the independent `ecmcSampler`
asyn port (address 0). Sampling takes place in the cyclic thread after the
safety plugin and before asyn publication/EtherCAT send. Source configuration,
block copying and waveform callbacks take place outside the cyclic thread.

## Current interface: continuous streaming

The service starts a continuous streaming session. The finite capture core
remains in the implementation and offline tests, but there is no selectable
finite capture command through this asyn service. In particular,
`SAMPLER_SAMPLES` is a readback, not a writable capture length.

| Parameter | Meaning |
| --- | --- |
| `SAMPLER_SOURCE1..32` | Source names; empty slots are unused |
| `SAMPLER_DIVISOR` | Sample every N cyclic ticks (1–65536, default 1) |
| `SAMPLER_PUBLISH_RATE` | Requested blocks/s (integer 1–100, default 20) |
| `SAMPLER_FRAME_MODE` | 0 = data waveform callbacks; 1 = framed callbacks |
| `SAMPLER_COMMAND` | 1 = start; 0 = stop; 2 = release |
| `SAMPLER_STATE` | 0 Idle, 1 Armed, 2 Running, 3 Complete, 4 Stopped, 5 Invalid |
| `SAMPLER_SAMPLES` | Calculated samples per block |
| `SAMPLER_RATE` | Sampling rate in Hz |
| `SAMPLER_PUBLISH_RATE_ACT` | Calculated block rate in Hz |
| `SAMPLER_COUNT` | Sample count in latest block |
| `SAMPLER_SESSION` | Session identifier |
| `SAMPLER_SEQUENCE` | Latest block sequence |
| `SAMPLER_FIRST_CYCLE` | First runtime-relative cycle in latest block |
| `SAMPLER_DROPPED` | Cumulative dropped-block count reported with latest block |
| `SAMPLER_INVALID_CHANNEL` | One-based rejected source slot at Start; runtime invalidation reports the active binding index |
| `SAMPLER_DATA1..32` | Latest Float64 sample blocks |
| `SAMPLER_FRAME1..32` | Latest framed Float64 blocks when frame mode is enabled |

Configure sources, divisor, publication rate and frame mode while idle.
A completed Start requires runtime admission and at least one supported source.
The sample rate is the cyclic frequency divided by the divisor. The block
length is the rounded ratio of sample rate to requested publication rate,
and must be 1–4096 samples. The actual block rate is sample rate divided by
block length. At 1 kHz, divisor 1 and 20 Hz publication yield 50 samples per
block. Stop and wait for terminal state and publisher completion before
releasing or reconfiguring; retry release if it is temporarily rejected.
Use a single controlling client per session.

## Sources

Supported source examples:

- `ax6.enc.actpos`: direct axis scalar.
- `ax5.status`, `ax5.control`: packed axis words.
- `ax5.status.3`: zero-based bit selection (busy).
- `plcs.plc1.static.value`: registered PLC scalar.
- `ec0.s2.positionActual01`: physical EtherCAT scalar entry.

Integer EtherCAT entries also support zero-based bit suffixes. The service
accepts Float32/Float64 and signed or unsigned scalar integers up to 32 bits.
Arrays, unsupported computed or unsynchronized sources, external axis
position setters and simulated EtherCAT entries are not supported by this
service. PLC values are the last stored values; sampling faster than the PLC
scan does not generate new PLC values.

## Block transport and synchronization

Frame mode includes six Float64 header values before the samples, in order:
session, sequence, first cycle, sample rate, divisor and cumulative dropped
blocks. Frame waveforms therefore need capacity for up to 4102 elements.
Only one waveform callback format is active per session; ordinary data
waveforms remain readable in frame mode.

Use matching session and sequence identifiers to associate channels; callbacks
are paced in groups and are not an atomic multi-channel delivery. Frame mode
is preferred when detecting gaps or aligning channels. The preallocated
single-producer/single-consumer buffer never waits for the reader or overwrites
a held block. If publication cannot keep up, blocks are dropped and reported;
a client must not assume every sample was delivered.

The non-RT service serializes source resolution and lifecycle changes.
Runtime exit closes sampling admission and acknowledges in-flight sampling
before source teardown. The independent sampler port does not acquire the
main asyn port lock; cyclic reads occur under the existing cyclic lock.
No new sampler mutex or waveform callback runs in the cyclic sampling path.

## Validation

See [hardware-free tests](../tests/README.md) for sampler core, source binding,
runtime gate and stream buffer regressions. These do not replace live IOC
streaming checks or target-system realtime performance measurements.
