"""Panel-side IMU stream endpoint helpers (kept out of the TFT renderer's package closure)."""

from __future__ import annotations

from urllib.parse import urlsplit, urlunsplit


def resolve_imu_stream_url(observer_url: str) -> str:
    """Resolve an observer origin or preserve an explicit SSE endpoint URL."""
    parts = urlsplit(observer_url)
    if parts.scheme not in {"http", "https"} or not parts.hostname:
        raise ValueError("IMU stream URL must use HTTP or HTTPS and include a host")
    try:
        parts.port
    except ValueError as error:
        raise ValueError("IMU stream URL must include a valid port") from error
    path = parts.path
    if path in {"", "/"}:
        path = "/stream"
    return urlunsplit((parts.scheme, parts.netloc, path, parts.query, ""))


# The operator-facing `/api/imu/*` routes the panel forwards to the IMU observer's loopback control
# server, with the path it serves them under. Anything else under `/api/imu/` (notably the raw-capture
# control) is deliberately not proxied.
OBSERVER_ROUTES = {
    ("GET", "/api/imu/history"): "/history",
    ("GET", "/api/imu/settings"): "/settings",
    ("POST", "/api/imu/settings"): "/settings",
}


def imu_observer_path(method: str, path: str) -> str | None:
    """The observer path for an allow-listed panel route, or None."""
    return OBSERVER_ROUTES.get((method, path))
