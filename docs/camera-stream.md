# Lyra camera-stream operations

The camera component serves only the Raspberry Pi camera live view through MediaMTX and the existing Lyra Tailnet panel. It does not record. Its systemd unit has no [Install] section, so it cannot be enabled and every boot starts with the camera off. The signaling port 8889 and ICE UDP/TCP port 8189 bind only to Lyra Tailnet IPv4 100.99.30.38. Tailscale Serve remains on the existing HTTPS panel route.

The control API checks HTTP readiness at 127.0.0.1:8889/cam/. The camera service therefore runs a small readiness supervisor on loopback port 8889. It answers only GET /cam/ and only reports ready after probing the real MediaMTX route at 100.99.30.38:8889/cam/. It does not relay WebRTC signaling. The actual signaling socket remains bound only to the Tailnet address.

This release restores the existing IMX708 Wide live stream. It does not add night mode, a NoIR camera, or infrared illumination.

## Release

The unit, the MediaMTX configuration and the readiness supervisor are part of every release ([`gimbal-release.md`](gimbal-release.md)). A push leaves the camera as it was: stopped, or running again on the new release. The MediaMTX binary v1.21.0 and the user `mediamtx` in the group `video` are set up once per SD card.

## Acceptance

1. Open the Lyra panel over its existing Tailnet HTTPS address. While the camera unit is not installed, the panel shows 尚未部署 and does not offer start.
2. Confirm the button is enabled while the service is installed but inactive. Start the camera from the panel and wait for a live WebRTC frame. In GET /api/status, gimbal.camera should report enabled=true and state=active.
3. Stop it from the panel. Confirm gimbal.camera reports enabled=false and state=inactive, systemd reports inactive, and no process listens on the Tailnet address at 8889 or 8189.
4. While active, inspect listeners with ss -lntupe and ss -lnupe. MediaMTX signaling must bind to 100.99.30.38:8889, and ICE must bind to 100.99.30.38:8189. The only other allowed socket is the readiness supervisor on 127.0.0.1:8889; it accepts only GET /cam/ and never relays WebRTC signaling. No wildcard or other interface bind is accepted.

## Status and troubleshooting

gimbal.camera.state in GET /api/status is systemd's own word for the unit: active, inactive or failed when it is installed, not-found when it is not, and an error text when systemd did not answer. The page offers the switch only in the first three.

If the camera is unavailable, inspect the exact system state without restarting the gimbal API:

```sh
systemctl status pan-tilt-gimbal-camera.service --no-pager
journalctl -u pan-tilt-gimbal-camera.service -n 100 --no-pager
rpicam-hello --list-cameras
/usr/local/bin/mediamtx --version
tailscale ip -4
ss -lntupe
```

A failed start answers POST /api/camera/power with status 400 and systemd's message. A message that the stream did not become ready means the API stopped the camera service after its readiness timeout. Read the panel status again before retrying.
