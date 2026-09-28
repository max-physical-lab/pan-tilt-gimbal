# Tailnet operator panel

## Purpose and layout

The gimbal dashboard is hosted on Lyra so it does not depend on Oscar being awake. It uses the existing Python standard-library HTTP panel and HTML; no separate frontend build, database, or container is required.

```text
Tailscale device browser
  └─ HTTPS: https://lyra-monitor.tail8c391d.ts.net
       └─ Tailscale Serve on Lyra
            └─ 127.0.0.1:8787  pan-tilt-gimbal-panel.service
                 ├─ Lyra Tailscale IP:8765  existing gimbal API
                 ├─ Lyra Tailscale IP:8766  existing Pi-fan API
                 └─ Lyra Tailscale IP:8889  camera API, when installed
```

The panel listener must remain on loopback. Tailscale Serve is the only web entry point; do not use Funnel, a public reverse proxy, or a LAN-wide listener. Access is limited to tailnet devices allowed by the tailnet ACL. Browser writes are same-origin and the panel checks the configured HTTPS origin and host.

## Services and ownership

- `pan-tilt-gimbal-panel.service` serves the page and proxies its API requests. It has no CAN, GPIO, or motor-device access.
- `pan-tilt-gimbal-api.service` remains the existing CAN-owning API. Do not restart it for a panel-only release: its startup path can clear control state and issue CAN stop/disable operations.
- `p900-fan-api.service`, the IMU observer, and TFT display are not changed by panel deployment.
- The camera module is currently absent and no camera service is installed. The page can load, but camera controls/stream are unavailable until that hardware and service return.

## Deploy, verify, and recover

Use `deploy/release-gimbal.sh` as the only release entry point. A panel release must contain exactly one runtime component (`tailnet-panel`), use the pinned deployer, pass the live Lyra preflight, and produce a release receipt. The deployer stages the exact committed artifacts, checks their hashes, backs up the previous panel state, switches the `current` link atomically, and restarts only `pan-tilt-gimbal-panel.service`.

Verification checks the process-reported release ID and loaded artifact hashes—not only files on disk—plus the page, motor/fan API proxies, loopback-only binding, and Tailscale HTTPS route. Release receipts are stored by the operator alongside the plan/preflight files; retain them for rollback. Rollback must use the receipt for the exact currently active panel release and refuses to reset Tailscale Serve if its configuration changed after deployment. If a failed publish cannot be read back exactly, recovery deliberately leaves that route untouched and reports that manual reconciliation is needed.

The release does not reboot Lyra. A release can be reported as runtime-verified; cold-boot persistence must be verified separately before claiming that status.
