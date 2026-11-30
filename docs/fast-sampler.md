# Fast sampler (experimental feature branch)

First stage: EPICS-independent finite capture core. 32 channels, one session,
integer cycle divisor, preallocated channel-major Float64 storage, explicit
terminal ownership handoff. No runtime hook or asyn registration yet.

The existing ecmcAsynPortDriver auxiliary-port mechanism propagates RT
refresh and callbacks to its children. Do NOT attach the sampler there:
use an independent non-RT asyn driver, following the RT logger architecture.

Source resolution must use existing ecmcDataAccess descriptors where safe.
Retain ownership outside RT; raw pointers must not be invalidated while
sampling. Descriptor lifetime is not sufficient by itself: configuration
and source teardown must be serialized against runtime exit. Audit computed
readers and reject non-RT-owned sources, arrays and lossy 64-bit integer
transport initially. No shared_ptr copies or destruction on RT.

Integration must serialize arm/release/result access with runtime transitions.
The RT hook belongs after ordinary producers and the safety plugin, before
asyn publication/EtherCAT send. Runtime exit must acknowledge stop before
source teardown. Verify actual cycle counter semantics and timing metadata.
No new allocations, locks, callbacks or whole-waveform copies on RT.

Next: bind real sources, integrate lifecycle, independent non-RT asyn driver
and fixed waveform records, Python backend, timing/overflow tests. Finite
capture first; streaming blocks later. No full ECMC build in this phase.

Runtime stage: the cyclic loop now contains a gated hook after the safety plugin
and before asyn publication. The gate stays closed in production until the
independent control service is connected. The runtime gate supports explicit
close and an in-flight acknowledgment; actual service must serialize control
and ensure teardown waits outside existing RT locks. 65536 samples/channel
(16 MiB) reserved in this experimental branch. Cycle index is runtime-relative.

Independent port ecmcSampler now exposes polled finite captures, with no
RT callbacks and no waveform copies before completion. Configure contiguous
SAMPLER_SOURCE1..32, SAMPLER_DIVISOR and SAMPLER_SAMPLES while Idle.
SAMPLER_COMMAND: 1=start, 0=stop, 2=release. SAMPLER_STATE:
0 Idle, 1 Armed, 2 Running, 3 Complete, 4 Stopped, 5 Invalid.
Read SAMPLER_COUNT, SAMPLER_RATE, SAMPLER_SESSION and SAMPLER_DATA1..32
after terminal state, then release. SAMPLER_INVALID_CHANNEL reports the
one-based source slot for a rejected source or a channel that became invalid
during capture. Capture max 65536 samples and 600 seconds.
Sources include direct axis scalars (for example, ax6.enc.actpos), PLC scalar
parameters registered under plcs. (for example, plcs.ax12.mon.lowsoftlim or
plcs.plc1.static.value), and physical EtherCAT inputs and outputs named
ecN.sM.entry. Append .bit with a zero-based bit index to select one bit of an
integer entry. Axis words use axN.status and axN.control. These words also
support a zero-based bit suffix, for example ax5.status.1 for enabled and
ax5.status.3 for busy. PLC channels sample the most recent value of the PLC variable.
Cyclic value sampling runs under the existing main asyn port lock, which
also serializes ordinary EPICS writes and IOC-shell ecmcWriteParam writes.
The sampler service itself never acquires that lock, including on Start:
source metadata is resolved under the sampler's non-RT control mutex while
runtime admission is open. Runtime close uses the same control mutex before
configuration or source teardown. The cyclic exit closes admission after
releasing RT locks and before publishing configuration mode. Simulated
entries and providers with other unsynchronized writers require separate support.
The sampler accepts float32/float64 and signed or unsigned scalar integers up
to 32 bits. Configuration and readout are serialized by a non-RT mutex; shutdown closes admission before exit hooks.
No automatic stream publication yet. One client must own the whole session.
