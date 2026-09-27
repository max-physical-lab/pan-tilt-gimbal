# Gimbal release CLI (Phase 1)

The release CLI creates a commit-pinned JSON manifest, then applies only a saved manifest through a registered component adapter. It uses Python 3.13 and the standard library only.

```sh
bash deploy/release-gimbal.sh plan --base <base-commit> > /tmp/gimbal-release.json
bash deploy/release-gimbal.sh verify --manifest /tmp/gimbal-release.json --preflight > /tmp/gimbal-preflight.json
bash deploy/release-gimbal.sh apply \
  --manifest /tmp/gimbal-release.json \
  --preflight /tmp/gimbal-preflight.json \
  --receipt /tmp/gimbal-release-receipt.json
bash deploy/release-gimbal.sh verify --manifest /tmp/gimbal-release.json
bash deploy/release-gimbal.sh rollback --receipt /tmp/gimbal-release-receipt.json
```

`plan` is local and read-only. It rejects candidates that are not the checked-out `HEAD` unless `--allow-non-head` is supplied; that option is for review only and never makes a manifest applicable. Dirty candidate paths are always rejected. Unrelated dirty files are not included. Save the JSON output explicitly if it is to be used by a later command.

`verify --preflight` performs read-only Lyra checks and emits a short-lived receipt. `apply` requires both saved files, revalidates commit and hashes, then invokes only the exact-hash-pinned `deploy/migrate-legacy-tft.sh` adapter for the P900-labelled legacy TFT migration. That adapter transfers its fixed five-file artifact list plus deterministically generated ST7789 firmware, stages and backs up the target state, checks the running TFT release ID from `/proc/<pid>/environ`, and reports runtime health. The resulting local release receipt records `rollback_supported: true`. Apply does not restart API/observer services, stop temporary experiments, toggle GPIO17, send CAN or motor commands, or reboot.

`rollback --receipt` accepts only a schema-valid, digest-valid successful receipt for exactly `legacy-tft-migration` with rollback support and a known backup. It invokes the deployer as `bash deploy/migrate-legacy-tft.sh --rollback <release-id>`; the target is fixed inside that deployer and the CLI has no host argument. The CLI accepts success only when the process exits 0 and stdout is exactly one line:

```text
TFT_MIGRATION_ROLLED_BACK release_id=<id> old_renderer=active runtime_panel=unchanged reboot_performed=no
```

On confirmed success, the local receipt is atomically changed to `status: rolled_back`, given a UTC rollback timestamp and SHA-256 of the exact success output, then resealed. A failed deployer or any extra, missing, or mismatched output leaves the local receipt unchanged. Rollback restores the old renderer and boot configuration without changing the panel device tree during the current boot.

The Pi's panel is created from the boot device tree and is not listed by `dtoverlay -l` (which reports runtime-loaded overlays only). Migration validates `/sys/bus/spi/devices/spi0.0/uevent` and its bound driver, never unloads/reloads the live SPI panel, and writes the renamed overlay include for the next boot. GPIO17 may be HIGH or LOW; migration records and preserves its observed state and never energizes the motors. `verify` reports current renderer/process identity, the observed runtime panel compatible, and `boot_persistence_verified` separately. If the current kernel still reports `p900-st7789`, the renderer can be runtime-verified while boot persistence remains pending; only a later authorized reboot can verify the renamed compatible on a cold start.

Initial TFT deploy helpers (`deploy-gimbal-tft-display.sh` and `deploy-gimbal-tft-status.sh`), API/observer deployers, and fan deployers are not approved by this CLI. Their components are mapped for review but `apply` refuses them. Unknown paths and services fail closed. Verification never infers a running release identity from installed-file hashes; absent process evidence is reported as `unknown`.

Repository tests validate manifest gates, mocked transport, service-state parsing, identity checks, and rollback receipts. A green unit-test run is not deployment proof: use the saved preflight and release receipts plus a fresh read-only `verify` result to distinguish deployed state from confirmed runtime state. TFT boot persistence is reported independently and requires a later authorized cold boot to verify.

The TFT verifier reads its root-owned migration receipt only through non-interactive, read-only sudo commands. It verifies the receipt and its release-scoped backup directory, and returns each individual check with the expected release identity and source commit. Operators running verification do not need direct filesystem access to protected receipts.

## Runtime ownership map and current release boundary

The manifest assigns each runtime path to one owner:

| Manifest component | Runtime owner | Release behavior |
| --- | --- | --- |
| `gimbal-control-runtime` | CAN-owning control core plus its shared control/protocol files | Apply refused until a quiescent, race-protected owner-handoff adapter exists. A core update is never a normal web publish. |
| `gimbal-api` | HTTP facade and its systemd drop-in | Apply refused until the facade-only adapter proves the core stays running and its leases/state are unchanged. |
| `local-panel` | Oscar LaunchAgent, panel server, and its embedded HTML | Apply refused until a local staged/atomic adapter and rollback are registered. |
| `imu-observer`, `fan-control`, `camera-stream`, watchdogs | Their named Lyra services | Apply refused until each has a scoped release/health/rollback adapter. |
| `legacy-tft-migration` | TFT renderer/backlight and boot overlay migration | The only currently apply-supported runtime component. |

The old `deploy-gimbal-api-atomic.sh`, `deploy-gimbal-imu-observer.sh`, and `deploy-gimbal-serial-isolation.sh` entrypoints now exit 64 before making changes. The former serial-isolation path disabled the Stewart service, and the former API deploy path did not implement the new core/facade ownership split; neither is a valid fallback. The serial owner handoff and generic apply/rollback contracts are not represented as complete merely because the source units or tests exist.

The API/Core/Observer and local panel report runtime fingerprints containing the loaded process start time, PID, per-process instance ID, and hashes of their entrypoint plus declared runtime files. `/api/status` exposes the active control-core instance ID and server clock. Every mutation key has the form `<control-owner-id>.<base36-unix-ms>.<random-nonce>`; the browser estimates the Pi clock from the status round trip, and the IMU motion test client obtains the same owner/time before sending control. Other direct API clients must follow this format and must never automatically retry a mutation whose outcome is unknown. A key from an earlier core process is rejected rather than becoming a fresh motor command after restart; stale timestamps are rejected before the action handler. Within one process, a bounded response cache is backed by a timestamp-bucketed fixed-memory Bloom filter: after a cache entry is evicted, the request is conservatively reported as outcome-unknown and is never executed again. A Bloom-filter false positive can reject a genuinely new action, but cannot duplicate an action.

The browser also sends a standalone request token for camera power because that operation belongs to the HTTP facade, not the CAN owner; camera availability therefore does not wait for the control-core identity. Confirmed legacy monolith responses retain the old motor-request behavior until the split facade is actually installed, while partial or malformed split identities fail closed. The control core is the sole systemd lifecycle owner of the runtime and persistent IMU-observer directories used by experiment capture and archival. The observer has only explicit write access; it does not declare or remove those directories. Runtime files are preserved across a core restart, and `ProtectSystem=strict` remains enabled.

The split core's one-time migration mode now requires two protected systemd credentials: an enabled handoff marker and its no-actuation token. They remain available across `Restart=on-failure`; a missing/partial pair fails startup before `ApiState` is constructed, rather than falling back to safe-start CAN commands. Only a reviewed privileged release adapter may remove the source pair after the new core and facade have both passed health checks. The core startup guard refuses to start while the legacy P900 API unit, the old monolithic API process, or any process holding the configured CAN serial device is present. All project SLCAN clients additionally take a non-blocking advisory lock on the opened device before sending setup bytes, then claim `TIOCEXCL`; this closes the old/new project-client startup race while retaining the guard against uncooperative TTY openers. The guard deliberately does not treat the new `pan-tilt-gimbal-api.service` facade as a legacy owner: systemd may already be activating that facade while its `Requires=` starts the core. These checks still do not replace the required atomic preflight/quiescence and handoff adapter.

The API/Core split is still not apply-supported. The currently installed monolithic API has no already-live control-drain endpoint, so a source-only change cannot prove that a human or another client will not submit a new motor command between a status read and stopping the old service. Do not restart the live API or install the split units until a race-free handoff method is independently demonstrated. This is an explicit deployment boundary, not a test or source-completion claim.
