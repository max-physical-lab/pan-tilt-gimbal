# Software boundaries

## Processes

| Process | Owns | Talks to |
|---|---|---|
| `tools/gimbal_control_api.py` | the CAN bus, GPIO17 motor power, planned motion, speed leases, the control HTTP API | its F5 pacer child; `systemctl` for the camera service |
| `tools/gimbal_panel.py` | the web pages and the browser's one origin | proxies to the control API, fan API, IMU observer and camera stream |
| `tools/gimbal_fan_api.py`, `tools/gimbal_imu_observer.py`, `tools/gimbal_tft_display.py` | cooling, the IMU, the status screen | the control API's `/api/status`, read only |

One control process holds the bus and answers HTTP. No other service opens the CAN adapter, so nothing has to agree on
who commands the drives. The adapter's tty is locked (`flock` and `TIOCEXCL` in `gimbalctl.can.bus`): a second control
process fails to open it instead of sharing it.

## Who may command

`/api/status` names the running process (`gimbal.control_owner_instance_id`) and its clock. Every motor and motion POST
carries an `Idempotency-Key` made from both, and `gimbalctl.service.mutation_idempotency` checks it before the command
runs: a key of an earlier process, a stale key or a changed payload is refused, and a repeated request gets its first
answer again. Commands that can start motion also say how long their sender waits, and are refused after that. The
rules are in [gimbal-can.md](gimbal-can.md); the browser's side is `web/core/control-client.mjs` alone.

Every planned path is one job in `jobs.jsonl`, on disk before its first setpoint; `/api/jobs` answers from that file what
became of it, also after a restart.

## Dependency direction

`src/gimbalctl/` holds domain logic, hardware adapters and protocols. It does not import `tools/` (the executables),
`web/` or `deploy/`. `ApiState` in `tools/gimbal_control_api.py` is the composition root: its behaviour lives in the
`tools/control_runtime/state_*.py` mixins, and collaborators receive the ports they need instead of `ApiState` itself.

## The CAN bus

- `ApiState.open_bus()` is the only production place that opens an `SlcanBus`; `ApiState.bus_session()` composes the
  one `CanOwnerRuntime` around it. Protocol, scheduling, feedback and motion helpers use that owner and never open a
  transport.
- `ApiState._start_f5_pacer()` is the only place that starts the F5 pacer child, at most once per opened bus and only
  when a trajectory needs paced frames. The child inherits the tty, becomes its sole writer (`SlcanBus.send` relays
  through it) and is closed before the owner and the bus.
- `tools/diagnostics/can_probe.py` opens the bus itself. Run it only with the control process stopped.

## Speed leases

`SpeedLeaseRegistry` owns each axis's speed generation, requested rate, lease expiry and the claim of its one operator.
It never sends CAN commands and never decides admission, fault handling or stop policy; that stays in `ApiState`.
Position and motor-power services receive the registry when they must end a lease.

`tests/architecture/test_architecture_boundaries.py` guards these rules on the source tree. It resolves ordinary
imports and constructor calls, not dynamic ones, and says nothing about what runs on Lyra.
