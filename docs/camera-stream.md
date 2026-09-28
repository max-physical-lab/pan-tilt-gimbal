# Lyra camera-stream operations

The camera component serves only the Raspberry Pi camera live view through MediaMTX and the existing Lyra Tailnet panel. It does not record. Its systemd unit is installed disabled; every boot starts with the camera off. The signaling port 8889 and ICE UDP/TCP port 8189 bind only to Lyra Tailnet IPv4 100.99.30.38. Tailscale Serve remains on the existing HTTPS panel route.

The active Lyra API currently checks HTTP readiness at 127.0.0.1:8889/cam/. The camera service therefore runs a small readiness supervisor on loopback port 8889. It answers only GET /cam/ and only reports ready after probing the real MediaMTX route at 100.99.30.38:8889/cam/. It does not relay WebRTC signaling. The actual signaling socket remains bound only to the Tailnet address.

This release restores the existing IMX708 Wide live stream. It does not add night mode, a NoIR camera, or infrared illumination.

## Release

The camera deployment is a separate manifest component and cannot be combined with a panel or control-service restart. From the repository root, after committing the camera release files, use the parent commit as the base:

```sh
bash deploy/release-gimbal.sh plan --base <parent-commit> > /tmp/camera-release.json
bash deploy/release-gimbal.sh verify --manifest /tmp/camera-release.json --preflight > /tmp/camera-preflight.json
bash deploy/release-gimbal.sh apply \
  --manifest /tmp/camera-release.json \
  --preflight /tmp/camera-preflight.json \
  --receipt /tmp/camera-release-receipt.json
bash deploy/release-gimbal.sh verify --manifest /tmp/camera-release.json
```

Preflight confirms Lyra identity and Pi model, the IMX708 is detected, MediaMTX is version v1.21.0, the service account belongs to video, Tailscale address and Serve route match, camera ports are free, and all three candidate artifacts match their reviewed hashes. It rejects a same-name systemd unit owned outside this release and checks exact, prefix, type-wide, and runtime drop-ins across systemd's unit search paths. Runtime parent directories must be root-owned with mode 0755; a missing directory is created with that exact mode regardless of umask. Apply validates the full backup, confirms the camera service stopped before changing files, installs atomically, reloads systemd, and leaves the camera stopped and disabled. It does not restart the gimbal API, control, panel, IMU observer, fan, TFT, or GPIO safety services. A failed install attempts to restore and read back the previous files and camera service state automatically.

The panel deployment is a separate release. It adds camera readiness to GET /api/status, validates POST /api/camera/power requests, rejects unavailable starts, and keeps stop requests passable even when readiness checks fail. Start or stream-readiness errors map to safe 503 responses. It restarts only the panel service.

## Acceptance

1. Open the Lyra panel over its existing Tailnet HTTPS address. Before the camera component is installed, the panel names the missing service or configuration and does not offer start; the stop action remains available as a safe recovery attempt.
2. After camera and panel releases pass, confirm the button is enabled while the service is installed but inactive. Start the camera from the panel and wait for a live WebRTC frame. GET /api/status should report available=true, enabled=true, and reason=camera_running.
3. Stop it from the panel. Confirm GET /api/status reports enabled=false and reason=camera_stopped, systemd reports inactive and disabled, and no process listens on the Tailnet address at 8889 or 8189.
4. While active, inspect listeners with ss -lntupe and ss -lnupe. MediaMTX signaling must bind to 100.99.30.38:8889, and ICE must bind to 100.99.30.38:8189. The only other allowed socket is the readiness supervisor on 127.0.0.1:8889; it accepts only GET /cam/ and never relays WebRTC signaling. No wildcard or other interface bind is accepted. The service must remain disabled at boot.

## Status and troubleshooting

The panel returns stable reason codes: service_not_installed, config_missing, supervisor_missing, mediamtx_missing, mediamtx_version_unsupported, tailnet_address_mismatch, configuration_invalid, service_not_loaded, service_state_unknown, camera_stopped, camera_running, and service_failed. The UI displays a short Traditional Chinese explanation.

If the camera is unavailable, inspect the exact system state without restarting the gimbal API:

```sh
systemctl status pan-tilt-gimbal-camera.service --no-pager
systemctl is-enabled pan-tilt-gimbal-camera.service
journalctl -u pan-tilt-gimbal-camera.service -n 100 --no-pager
rpicam-hello --list-cameras
/usr/local/bin/mediamtx --version
tailscale ip -4
ss -lntupe
```

A start error is returned as 503 with a safe message. A message that the stream did not become ready means the API stopped the camera service after its readiness timeout. Read the panel status again before retrying. Do not enable the unit to make the button work.

## Rollback

Use the receipt created by apply. Rollback validates every backup before changing anything, confirms the deployed unit, configuration, and supervisor still match their recorded hashes and modes, and refuses if systemd drop-ins appeared after deployment. It then stops the camera service, restores the prior files and camera service state, reloads systemd, and reads the restored files and service state back before it reports success. If rollback fails after changing state, it restores and verifies the active release and the service state from before rollback, then reports that the rollback did not complete. It never removes or changes the existing MediaMTX binary and does not touch the gimbal API or other services.

```sh
bash deploy/release-gimbal.sh rollback --receipt /tmp/camera-release-receipt.json
bash deploy/release-gimbal.sh verify --manifest /tmp/camera-release.json
```

If a file changed after deployment, rollback stops and reports that conflict rather than overwriting the change. Review the active file and the saved backup under /var/backups/pan-tilt-gimbal-camera-stream before deciding the next recovery step.

The apply receipt compares preserved service snapshots exactly, including process IDs, to prove the camera release itself did not restart them. Later verification compares their load, active, enabled, and unit-file states so an intentional panel-only release can restart the panel without invalidating the camera release check.
