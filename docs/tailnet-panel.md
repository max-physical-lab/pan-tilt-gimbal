# Tailnet operator panel

## Purpose and layout

The gimbal dashboard is hosted on Lyra so it does not depend on Oscar being awake. The Python standard-library service owns HTTP, same-origin proxying, and the read-only shared telemetry collector. The page is semantic HTML plus standalone CSS and native ES modules; no frontend build system, database, or container is required.

```text
Tailscale device browser
  ├─ HTTPS: https://lyra-monitor.tail8c391d.ts.net
  │    └─ Tailscale Serve on Lyra → 127.0.0.1:8787  pan-tilt-gimbal-panel.service
  │         ├─ Lyra Tailscale IP:8765  gimbal control API (the CAN owner)
  │         └─ Lyra Tailscale IP:8766  existing Pi-fan API
  │              └─ /cam/* proxy → Lyra Tailscale IP:8889  MediaMTX WebRTC/WHEP signaling
  └─ WebRTC media: ICE UDP/TCP → Lyra Tailscale IP:8189
```

The panel listener must remain on loopback. Tailscale Serve is the only web entry point; do not use Funnel, a public reverse proxy, or a LAN-wide listener. Access is limited to tailnet devices allowed by the tailnet ACL. Browser writes are same-origin and the panel checks the configured HTTPS origin and host.

Camera power is controlled through `POST /api/camera/power` on the gimbal control API. The browser reaches MediaMTX's WebRTC/WHEP signaling through the panel's same-origin `/cam/*` proxy; ICE media flows directly over UDP/TCP to Lyra's Tailnet address. MediaMTX signaling and ICE bind only to Lyra's Tailnet IPv4 address. The camera systemd component remains disabled at boot and starts only when the panel requests it.

## Code ownership and shared telemetry

- `web/system.html`, `web/motor.html`, `web/sensors.html`, `web/host-cooling.html`, and `web/motor-cooling.html` are interactive pages served at their respective paths (`/system.html`, `/motor.html`, `/sensors.html`, `/host-cooling.html`, `/motor-cooling.html`); `/` serves `system.html` as the default home page. Each page's module tree is organized under `web/shell.mjs` (shared shell), `web/core/` (API client, polling), `web/motor/`, `web/cooling/`, `web/system/`, `web/sensors/`, and `web/ui/` (shared UI components; `live-chart.mjs`, `ring.mjs`, `decimate.mjs` and `chart.mjs` are the one rolling-chart module the IMU and power curves share).
- `src/gimbalctl/panel/web_assets.py` serves every `.html`, `.mjs`, and `.css` file under `web/` at `/<relative path>`.
- `web/core/control-client.mjs` is the one client for motor control: it takes the control process's identity and clock from `/api/status` and stamps every command with them. Other modules do not embed device access or control logic. The panel proxies `/api/imu/stream` to the existing IMU observer's SSE stream (at the observer's configured `stream_hz`, 52 Hz by default). It also forwards an exact allow-list to the observer's loopback control server, under the observer's own paths: `GET /api/imu/history` → `/history`, `GET`/`POST /api/imu/settings` → `/settings` (`gimbalctl.panel.imu_stream.imu_observer_path`); the raw-capture control is deliberately not forwarded, and the observer's 400/409 status and reason reach the browser unchanged. The sensors page (`/sensors.html`) polls `/api/imu/history` and `/api/power-monitor/history` (`since` cursor, `source_id` and Pi `server_monotonic` for restart detection and clock alignment) and shows envelope bands so spikes survive any time window; its rate controls post to `/api/imu/settings` and `/api/power-monitor/settings`. The panel's `--imu-url` accepts either the observer origin (which resolves to `/stream`) or a complete explicit SSE endpoint path; non-root paths are preserved as-is. A configured query string is retained byte-for-byte and takes precedence over browser query options, which avoids changing signed URLs.
- The display mirror is owned by `web/system/display-mirror.mjs`, which validates renderer-output PNG, checks freshness and integrity, and handles polling with adaptive retry intervals. It is mounted by `web/system/display-card.mjs` on the system page.
- GPIO on/off fan hardware exposes only Auto/Full/Off and its supported start-temperature/hysteresis settings. PWM-only controls stay hidden unless the live fan driver confirms PWM capability; the panel does not infer variable speed from a GPIO switch.

## Services and ownership

- `pan-tilt-gimbal-panel.service` serves the page and proxies its API requests. It has no CAN, GPIO, or motor-device access.
- `pan-tilt-gimbal-api.service` owns the CAN bus and serves the control API. Restarting it can clear control state and issue CAN stop/disable operations.
- The camera stream is an isolated, on-demand systemd component. Its status is part of the control API's `/api/status`, and its media endpoints do not replace or expose the gimbal control API.

## Deploy

The page is shipped together with every other service: see [`gimbal-release.md`](gimbal-release.md). The Tailscale Serve route is set up once per host and is not part of a release.
