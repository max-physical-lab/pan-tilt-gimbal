# Tailnet operator panel

## Purpose and layout

The gimbal dashboard is hosted on Lyra so it does not depend on Oscar being awake. The Python standard-library service owns HTTP, same-origin proxying, and the read-only shared telemetry collector. The page is semantic HTML plus standalone CSS and native ES modules; no frontend build system, database, or container is required.

```text
Tailscale device browser
  ├─ HTTPS: https://lyra-monitor.tail8c391d.ts.net
  │    └─ Tailscale Serve on Lyra → 127.0.0.1:8787  pan-tilt-gimbal-panel.service
  │         ├─ Lyra Tailscale IP:8765  existing gimbal API
  │         └─ Lyra Tailscale IP:8766  existing Pi-fan API
  │              └─ /cam/* proxy → Lyra Tailscale IP:8889  MediaMTX WebRTC/WHEP signaling
  └─ WebRTC media: ICE UDP/TCP → Lyra Tailscale IP:8189
```

The panel listener must remain on loopback. Tailscale Serve is the only web entry point; do not use Funnel, a public reverse proxy, or a LAN-wide listener. Access is limited to tailnet devices allowed by the tailnet ACL. Browser writes are same-origin and the panel checks the configured HTTPS origin and host.

Camera power is controlled through `POST /api/camera/power` on the existing gimbal API. The browser reaches MediaMTX's WebRTC/WHEP signaling through the panel's same-origin `/cam/*` proxy; ICE media flows directly over UDP/TCP to Lyra's Tailnet address. MediaMTX signaling and ICE bind only to Lyra's Tailnet IPv4 address. The camera systemd component remains disabled at boot and starts only when the panel requests it.

## Code ownership and shared telemetry

- `web/gimbal_panel.html` owns the main panel page structure and control labels; `web/gimbal_panel.css` owns its presentation. The page's module script composes feature modules (`gimbal_pose_controls.mjs`, `gimbal_control_interlocks.mjs`, `gimbal_stop_requests.mjs`, `gimbal_telemetry_history.mjs`, `gimbal_display_mirror.mjs`) and owns page-level polling/cleanup.
- `web/v2/motor.html`, `web/v2/host-cooling.html`, `web/v2/motor-cooling.html`, and `web/v2/system.html` are separate interactive pages served at `/v2/motor.html`, `/v2/host-cooling.html`, `/v2/motor-cooling.html`, and `/v2/system.html`; each loads its own module tree from `web/v2/core/`, `web/v2/motor/`, `web/v2/cooling/`, `web/v2/system/`, and `web/v2/ui/`.
- `web/gimbal_control_api_client.mjs` is the shared API client; other modules do not embed device access or control logic. The panel proxies `/api/imu/stream` to the existing IMU observer's SSE stream (52 Hz samples). The panel's `--imu-url` accepts either the observer origin (which resolves to `/stream`) or a complete explicit SSE endpoint path; non-root paths are preserved as-is. A configured query string is retained byte-for-byte and takes precedence over browser query options, which avoids changing signed URLs.
- Browser-local telemetry is owned by `web/gimbal_telemetry_history.mjs`, which retains raw 52 Hz IMU samples for 60 seconds in memory, then one-second per-signal extrema through a six-hour window in IndexedDB. System health is sampled about every five seconds. History is browser-local, stored per-session in the browser's database, and starts fresh when the page is reloaded or the browser cache is cleared.
- The one dashboard timeline uses a shared time window and follow/pause control for IMU, host health, power-state flags, and events. Each numeric signal has its own robust display scale; clipping markers do not replace its reported real extrema. Pausing freezes only the viewport, not collection. Motor traces are an optional short-lived overlay from the control API, not six-hour history.
- GPIO on/off fan hardware exposes only Auto/Full/Off and its supported start-temperature/hysteresis settings. PWM-only controls stay hidden unless the live fan driver confirms PWM capability; the panel does not infer variable speed from a GPIO switch.

## Services and ownership

- `pan-tilt-gimbal-panel.service` serves the page and proxies its API requests. It has no CAN, GPIO, or motor-device access.
- `pan-tilt-gimbal-api.service` remains the existing CAN-owning API. Do not restart it for a panel-only release: its startup path can clear control state and issue CAN stop/disable operations.
- The shared `pan-tilt-gimbal-fan-api.service`, IMU observer, and TFT display are not changed by panel deployment.
- The camera stream is an isolated, on-demand systemd component. Camera status is surfaced by the panel, and its media endpoints do not replace or expose the gimbal control API.

## Deploy, verify, and recover

Use `deploy/release-gimbal.sh` as the only release entry point. A panel release must contain exactly one runtime component (`tailnet-panel`), use the pinned deployer, pass the live Lyra preflight, and produce a release receipt. The deployer stages the exact committed artifacts, checks their hashes, backs up the previous panel state, switches the `current` link atomically, and restarts only `pan-tilt-gimbal-panel.service`.

Verification checks the process-reported release ID and loaded artifact hashes—not only files on disk—plus the page, motor/fan API proxies, loopback-only binding, and Tailscale HTTPS route. Release receipts are stored by the operator alongside the plan/preflight files; retain them for rollback. Rollback must use the receipt for the exact currently active panel release and refuses to reset Tailscale Serve if its configuration changed after deployment. If a failed publish cannot be read back exactly, recovery deliberately leaves that route untouched and reports that manual reconciliation is needed.

The release does not reboot Lyra. A release can be reported as runtime-verified; cold-boot persistence must be verified separately before claiming that status.
