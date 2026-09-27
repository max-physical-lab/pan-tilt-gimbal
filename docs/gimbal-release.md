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
