from __future__ import annotations

import gzip
import json
import threading

from gimbalctl.service.status_response_cache import StatusResponseCache
from waiting import join, wait_until


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def make(ttl: float = 1.0):
    clock = Clock()
    builds: list[int] = []

    def build():
        builds.append(1)
        payload = {"n": len(builds), "pad": "x" * 2000}
        return payload, json.dumps(payload).encode()

    return StatusResponseCache(build, ttl_seconds=ttl, clock=clock), clock, builds


def test_builds_once_within_the_ttl_and_serves_gzip_and_a_stable_etag() -> None:
    cache, clock, builds = make()
    first = cache.get()
    clock.now += 0.9
    second = cache.get()
    assert second is first and len(builds) == 1
    assert gzip.decompress(first.gzip_body) == first.body and len(first.gzip_body) < len(first.body) / 4
    clock.now += 0.2
    third = cache.get()
    assert len(builds) == 2 and third.etag != first.etag and third.value["n"] == 2


def test_invalidate_forces_the_next_read_to_rebuild() -> None:
    cache, _clock, builds = make()
    cache.get()
    cache.invalidate()
    cache.get()
    assert len(builds) == 2


def test_invalidation_during_a_build_leaves_the_entry_stale() -> None:
    clock = Clock()
    builds: list[int] = []
    holder: dict[str, StatusResponseCache] = {}

    def build():
        builds.append(1)
        if len(builds) == 1:
            holder["cache"].invalidate()  # a mutation lands while we build
        return {"n": len(builds)}, b"{}"

    cache = StatusResponseCache(build, ttl_seconds=10.0, clock=clock)
    holder["cache"] = cache
    cache.get()
    cache.get()
    assert len(builds) == 2


def test_concurrent_readers_share_one_build() -> None:
    clock = Clock()
    gate = threading.Event()
    builds: list[int] = []

    def build():
        builds.append(1)
        wait_until(gate.is_set)
        return {"n": 1}, b"{}"

    cache = StatusResponseCache(build, ttl_seconds=10.0, clock=clock)
    results: list[object] = []
    threads = [threading.Thread(target=lambda: results.append(cache.get())) for _ in range(8)]
    for thread in threads:
        thread.start()
    gate.set()
    for thread in threads:
        join(thread)
    assert len(builds) == 1 and len({id(item) for item in results}) == 1 and len(results) == 8


def test_small_bodies_are_not_compressed() -> None:
    cache = StatusResponseCache(lambda: ({}, b"{}"), ttl_seconds=1.0)
    assert cache.get().gzip_body == b""
