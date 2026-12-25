# Lyra camera-stream operations

The camera component serves only the Raspberry Pi camera live view through MediaMTX and the existing Lyra Tailnet panel. It does not record. Its systemd unit has no [Install] section, so it cannot be enabled and every boot starts with the camera off. The signaling port 8889 and ICE UDP/TCP port 8189 bind only to Lyra Tailnet IPv4 100.99.30.38. Tailscale Serve remains on the existing HTTPS panel route.

The active Lyra API currently checks HTTP readiness at 127.0.0.1:8889/cam/. The camera service therefore runs a small readiness supervisor on loopback port 8889. It answers only GET /cam/ and only reports ready after probing the real MediaMTX route at 100.99.30.38:8889/cam/. It does not relay WebRTC signaling. The actual signaling socket remains bound only to the Tailnet address.

This release restores the existing IMX708 Wide live stream. It does not add night mode, a NoIR camera, or infrared illumination.

## Release

The unit, the MediaMTX configuration and the readiness supervisor are part of every release ([`gimbal-release.md`](gimbal-release.md)). A push leaves the camera as it was: stopped, or running again on the new release. The MediaMTX binary v1.21.0 and the user `mediamtx` in the group `video` are set up once per SD card.

The panel adds camera readiness to GET /api/status, validates POST /api/camera/power requests, rejects unavailable starts, and keeps stop requests passable even when readiness checks fail. Start or stream-readiness errors map to safe 503 responses.

## Acceptance

1. Open the Lyra panel over its existing Tailnet HTTPS address. While something the camera needs is missing, the panel names it and does not offer start; the stop action remains available as a safe recovery attempt.
2. Confirm the button is enabled while the service is installed but inactive. Start the camera from the panel and wait for a live WebRTC frame. GET /api/status should report available=true, enabled=true, and reason=camera_running.
3. Stop it from the panel. Confirm GET /api/status reports enabled=false and reason=camera_stopped, systemd reports inactive, and no process listens on the Tailnet address at 8889 or 8189.
4. While active, inspect listeners with ss -lntupe and ss -lnupe. MediaMTX signaling must bind to 100.99.30.38:8889, and ICE must bind to 100.99.30.38:8189. The only other allowed socket is the readiness supervisor on 127.0.0.1:8889; it accepts only GET /cam/ and never relays WebRTC signaling. No wildcard or other interface bind is accepted.

## Status and troubleshooting

The panel returns stable reason codes: mediamtx_missing, mediamtx_version_unsupported, tailnet_address_mismatch, service_not_loaded, service_state_unknown, camera_stopped, camera_running, and service_failed. The UI displays a short Traditional Chinese explanation.

If the camera is unavailable, inspect the exact system state without restarting the gimbal API:

```sh
systemctl status pan-tilt-gimbal-camera.service --no-pager
journalctl -u pan-tilt-gimbal-camera.service -n 100 --no-pager
rpicam-hello --list-cameras
/usr/local/bin/mediamtx --version
tailscale ip -4
ss -lntupe
```

A start error is returned as 503 with a safe message. A message that the stream did not become ready means the API stopped the camera service after its readiness timeout. Read the panel status again before retrying.
