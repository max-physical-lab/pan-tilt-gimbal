"""Share one serialized status response between all pollers.

The panel, TFT, fan and IMU services each poll ``/api/status`` about once a
second. Building it (deep copies, a runtime snapshot under the planner lock,
JSON encoding of ~68 KB) cost ~100 ms of GIL time per request on Lyra, which
both lagged the web UI and stretched the 500 Hz control pass to 15-38 ms. This
cache builds once per TTL (single flight), keeps the encoded and the gzip bytes
and an ETag, and is invalidated by anything that changes state (a mutation, a
recorded event) so a read after a write is never stale.
"""

from __future__ import annotations

import gzip
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Generic, TypeVar

T = TypeVar("T")

# How long ago the served page was built. The body is shared by its readers, so its own ages and clock stand still.
RESPONSE_AGE_HEADER = "X-Response-Age-Seconds"


@dataclass(frozen=True, slots=True)
class CachedResponse(Generic[T]):
    value: T
    body: bytes
    gzip_body: bytes
    etag: str
    built_at: float


class StatusResponseCache(Generic[T]):
    def __init__(
        self,
        build: Callable[[], tuple[T, bytes]],
        *,
        ttl_seconds: float,
        clock: Callable[[], float] = time.monotonic,
        min_gzip_bytes: int = 512,
    ) -> None:
        self._build = build
        self._ttl = ttl_seconds
        self._clock = clock
        self._min_gzip_bytes = min_gzip_bytes
        self._lock = threading.Lock()
        self._build_lock = threading.Lock()
        self._cached: CachedResponse[T] | None = None
        self._generation = 0
        self._built_generation = -1
        self._sequence = 0

    def invalidate(self) -> None:
        """Mark the cache stale; the next ``get`` rebuilds."""

        with self._lock:
            self._generation += 1

    def _fresh(self) -> CachedResponse[T] | None:
        with self._lock:
            cached = self._cached
            if (
                cached is not None
                and self._built_generation == self._generation
                and self._clock() - cached.built_at < self._ttl
            ):
                return cached
        return None

    def get(self) -> CachedResponse[T]:
        fresh = self._fresh()
        if fresh is not None:
            return fresh
        with self._build_lock:
            # Another caller may have rebuilt while this one waited.
            fresh = self._fresh()
            if fresh is not None:
                return fresh
            with self._lock:
                generation = self._generation
            value, body = self._build()
            gzip_body = (
                gzip.compress(body, compresslevel=1, mtime=0) if len(body) >= self._min_gzip_bytes else b""
            )
            with self._lock:
                self._sequence += 1
                cached = CachedResponse(value, body, gzip_body, f'"{self._sequence:x}"', self._clock())
                self._cached = cached
                # An invalidation during the build leaves the entry stale.
                self._built_generation = generation
            return cached
