"""The key gate every motor and motion command passes: one action per key, and no action for a key that cannot be trusted."""

from __future__ import annotations

import threading
import time

import pytest
from control.motion_api_support import TEST_CONTROL_OWNER_ID, _mutation_headers
from gimbalctl.service.mutation_idempotency import (
    IDEMPOTENCY_CACHE_TTL_SECONDS,
    IDEMPOTENCY_MAX_FUTURE_SKEW_MS,
    IDEMPOTENCY_MAX_KEY_AGE_MS,
    MutationIdempotencyGate,
    validate_idempotency_key,
)
from waiting import join

STOP = ("/api/motor/stop", {"node_id": 1})
DONE = {"http_status": 200, "body": {"status": "stopped"}}


@pytest.fixture()
def gate() -> MutationIdempotencyGate:
    return MutationIdempotencyGate(TEST_CONTROL_OWNER_ID)


def new_key(*, shifted_ms: int = 0) -> str:
    return _mutation_headers(shifted_ms=shifted_ms)["Idempotency-Key"]


@pytest.mark.parametrize(
    ("shifted_ms", "status", "says"),
    [
        (-IDEMPOTENCY_MAX_KEY_AGE_MS - 1, 409, {"error": "expired_mutation_key", "outcome_unknown": True, "retry_requires_new_key": True}),
        (IDEMPOTENCY_MAX_FUTURE_SKEW_MS + 60_000, 400, {"message": "mutation key timestamp is too far in the future"}),
    ],
)
def test_a_key_from_outside_the_time_window_gets_no_claim(gate, shifted_ms, status, says) -> None:
    decision = gate.begin(new_key(shifted_ms=shifted_ms), *STOP)
    assert decision.claim is None and decision.response["http_status"] == status
    assert decision.response["body"].items() >= says.items()


def test_a_key_without_owner_and_time_gets_no_claim(gate) -> None:
    decision = gate.begin("speed-request-0001", *STOP)
    assert decision.claim is None and decision.response["http_status"] == 400


def test_a_key_whose_answer_is_gone_is_not_run_again(gate) -> None:
    key = new_key()
    gate.finish(gate.begin(key, *STOP).claim, DONE)
    assert gate.begin(key, *STOP).response == DONE

    gate.expire_cache(time.monotonic() + IDEMPOTENCY_CACHE_TTL_SECONDS + 1)

    retry = gate.begin(key, *STOP)
    assert retry.claim is None and retry.response["http_status"] == 409
    assert retry.response["body"].items() >= {"status": "unknown", "outcome_unknown": True, "retry_requires_new_key": True}.items()


def test_a_key_used_for_another_route_gets_no_claim(gate) -> None:
    key = new_key()
    gate.finish(gate.begin(key, *STOP).claim, DONE)
    other = gate.begin(key, "/api/motor/zero", STOP[1])
    assert other.claim is None and other.response["http_status"] == 409
    assert "different operation or payload" in other.response["body"]["message"]


def test_a_repeat_during_the_action_waits_for_its_answer(gate) -> None:
    key = new_key()
    claim = gate.begin(key, *STOP).claim
    repeats: list[object] = []
    repeat = threading.Thread(target=lambda: repeats.append(gate.begin(key, *STOP)))
    repeat.start()
    time.sleep(0.05)
    assert repeats == []
    gate.finish(claim, DONE)
    join(repeat)
    assert repeats[0].claim is None and repeats[0].response == DONE


@pytest.mark.parametrize("key", ["", "short", "has space", "bad/key", "x" * 129])
def test_a_key_with_unsafe_characters_or_length_is_refused(key: str) -> None:
    with pytest.raises(ValueError, match="Idempotency-Key"):
        validate_idempotency_key(key)
