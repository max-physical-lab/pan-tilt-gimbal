# Software boundaries

This document records a few source-level rules that protect the project's
current ownership boundaries. It is intentionally narrower than a complete
architecture review: a passing guard does not mean large modules are well
factored, that the split control-core deployment is supported, or that Lyra is
running the source described here.

## Dependency direction

`src/gimbalctl/` is the reusable project package. It may contain domain logic,
hardware adapters, protocols, and application helpers, but it must not import
the executable composition layer (`tools/`), browser assets (`web/`), or host
release machinery (`deploy/`). Executables and adapters depend on the package;
the package does not reach back into its callers. Keep hardware-specific
dependencies behind a small port when a lower-level component needs them.

`tests/architecture/test_architecture_boundaries.py` checks Python imports in
`src/gimbalctl/` with the AST and reports each forbidden import with its source
location. It does not infer dependency direction from filenames or enforce an
arbitrary module-size threshold.

## CAN construction and ownership

The supported legacy API composes one `CanOwnerRuntime` inside
`ApiState.bus_session()`. That owner receives an already-created `SlcanBus`;
protocol, scheduling, feedback, and motion helpers use the injected owner/bus
and must not open another transport.

`ApiState._start_f5_pacer()` is the only production `F5Pacer` construction
site. It is the session's `start_tx_pacer` port, called through
`CanBusSessionService.ensure_pacer()` at most once per opened bus, and only by
the motion loop when a trajectory needs paced frames (opening a bus never waits
for a child). The child process inherits that bus's tty descriptor, becomes its sole writer
(`SlcanBus.send` relays through it), and is closed before the owner and the bus
in `CanBusSessionService.drop()`. The child never constructs an `SlcanBus` and
imports only the standard library.

`ApiState.open_bus()` is the only production SLCAN construction site. The
standalone `tools/diagnostics/can_probe.py` is the explicit diagnostic exception:
it opens a transport only when run as a separate diagnostic process, after the
active CAN owner has been stopped. It must never run concurrently with the
API/control service. The guard resolves module-scope imports for direct
constructor calls, rejects imports of these constructor types or modules
inside functions and classes, and ignores names shadowed by function arguments
or assigned function-local names.

This is a small boundary check, not a Python name-resolution engine. It does
not follow dynamically assigned aliases, reflection, or imports constructed
at runtime, and does not model every comprehension, class-body name, or
`global`/`nonlocal` scope rule. A new composition site still requires an
intentional review and an update to this contract.

These source checks prevent accidental second owners in this repository; they
do not prove process-level exclusion, deployment handoff safety, or live CAN
ownership. Those remain responsibilities of the release/startup guards and
fresh host readback documented in [the release guide](gimbal-release.md).

## Speed-lease state ownership

`SpeedLeaseRegistry` owns each axis's speed-command generation, requested
platform angular velocity in rad/s, quantized F6 motor-RPM field, lease expiry,
heartbeat time, last-command time, and the claim of the one operator who may
command a speed. A heartbeat must match generation,
requested rate, and F6 field exactly. It is a thread-safe state owner only: it
never sends F6/CAN commands and does not decide API admission, fault handling,
or stop policy. `ApiState` remains the composition root and keeps command
dispatch and hardware transactions. Position and motor-power
services receive the registry explicitly when their lifecycle transitions
must invalidate a speed generation and clear its lease. The motion-trace sample
tail and CAN-enable observation cache remain separate API-owned state.

The architecture guard rejects direct access to the old raw lease fields from
production modules and keeps the CAN-enable cache behind `ApiState` accessors.
Mutations continue to follow the established motor-command gate and experiment
lock order; the registry uses its own narrow lock for atomic per-axis updates.

## Change rule

When a new supported CAN owner is introduced, first implement and review an
atomic handoff, release/rollback path, and runtime identity. Then update the
constructor allowlist and this document in the same change. Do not loosen the
guard merely to make a test pass. Keep each implementation change within one
clear responsibility, and split collaborators by change reason and dependency
direction rather than by a line-count target.
