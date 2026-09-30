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

- `web/gimbal_panel.html` owns page structure and control labels; `web/assets/panel.css` owns presentation. `web/assets/js/app.js` only composes feature modules and owns page-level polling/cleanup.
- `web/assets/js/{motor,telemetry}/*.mjs` and the camera, fan, system, readiness, and display-mirror modules each own one UI domain. Modules use the shared API client; they do not embed server-side data collection or device access.
- `src/gimbalctl/telemetry/history.py` owns bounded in-memory history, downsampling, event/gap retention, and session cursors. `collector.py` reads only the existing gimbal HTTP GET endpoints; `imu_sse.py` consumes only the existing loopback observer SSE stream. The panel's `--imu-url` accepts either the observer origin (which resolves to `/stream`) or a complete explicit SSE endpoint path; non-root paths are preserved as-is. A configured query string is retained byte-for-byte and takes precedence over browser query options, which avoids changing signed URLs. Startup logs omit URL userinfo, path, and query; failed custom endpoints are described by class without echoing their path. None opens I²C, CAN, GPIO, or the TFT.
- One panel process is the shared source for all Tailnet browsers. It retains raw 52 Hz IMU samples for 60 seconds, then one-second per-signal extrema through a six-hour window; system health is sampled about every five seconds and plotted at the source update time estimated from `age_seconds` (while retaining receive time separately). Events are rehydrated from the API's retained event list; skipped sequence ranges are kept and shown as gap markers instead of implying a complete log. History is RAM-only and starts a new session when the panel process restarts.
- Telemetry source responses are capped at 4 MiB; retained event count and each event's detail payload are separately bounded, so malformed or unusually large source data cannot grow panel history without limit.
- `/api/telemetry/history` returns a bounded snapshot; `/api/telemetry/stream` fans the same samples and events out over SSE. The IMU reader waits longer than the source keepalive interval and explicitly closes its active response during shutdown. Session-bound cursors force browsers to reload the snapshot after a service restart or missed stream window instead of joining histories from different process lifetimes. Slow subscribers receive a reset signal and recover from the snapshot endpoint. Subscriber count, queues, event details, raw IMU duration, and chart points are all bounded.
- The one dashboard timeline uses a shared time window and follow/pause control for IMU, host health, power-state flags, and events. Each numeric signal has its own robust display scale; clipping markers do not replace its reported real extrema. Pausing freezes only the viewport, not collection. Motor traces are an optional short-lived overlay from the control API, not six-hour history.
- GPIO on/off fan hardware exposes only Auto/Full/Off and its supported start-temperature/hysteresis settings. PWM-only controls stay hidden unless the live fan driver confirms PWM capability; the panel does not infer variable speed from a GPIO switch.

## Services and ownership

- `pan-tilt-gimbal-panel.service` serves the page and proxies its API requests. It has no CAN, GPIO, or motor-device access.
- `pan-tilt-gimbal-api.service` remains the existing CAN-owning API. Do not restart it for a panel-only release: its startup path can clear control state and issue CAN stop/disable operations.
- `p900-fan-api.service`, the IMU observer, and TFT display are not changed by panel deployment. Restarting the panel intentionally clears only its RAM history; it does not restart the IMU observer or hardware services.
- The camera stream is an isolated, on-demand systemd component. Camera status is surfaced by the panel, and its media endpoints do not replace or expose the gimbal control API.

## Deploy, verify, and recover

Use `deploy/release-gimbal.sh` as the only release entry point. A panel release must contain exactly one runtime component (`tailnet-panel`), use the pinned deployer, pass the live Lyra preflight, and produce a release receipt. The deployer stages the exact committed artifacts, checks their hashes, backs up the previous panel state, switches the `current` link atomically, and restarts only `pan-tilt-gimbal-panel.service`.

Verification checks the process-reported release ID and loaded artifact hashes—not only files on disk—plus the page, motor/fan API proxies, loopback-only binding, and Tailscale HTTPS route. Release receipts are stored by the operator alongside the plan/preflight files; retain them for rollback. Rollback must use the receipt for the exact currently active panel release and refuses to reset Tailscale Serve if its configuration changed after deployment. If a failed publish cannot be read back exactly, recovery deliberately leaves that route untouched and reports that manual reconciliation is needed.

The release does not reboot Lyra. A release can be reported as runtime-verified; cold-boot persistence must be verified separately before claiming that status.
