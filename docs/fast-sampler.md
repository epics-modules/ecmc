# Fast sampler (experimental feature branch)

First stage: EPICS-independent finite capture core. Eight channels, one session,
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
(4 MiB) reserved in this experimental branch. Cycle index is runtime-relative.
