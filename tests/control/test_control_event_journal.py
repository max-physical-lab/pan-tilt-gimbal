from __future__ import annotations

import json
import threading
from pathlib import Path

from control_runtime.control_event_journal import ControlEventJournal
from waiting import join


def _record(sequence: int, *, marker: str = "event") -> dict[str, object]:
    return {"sequence": sequence, "event": marker}


def test_restore_recovers_valid_rows_from_malformed_oversized_tail(tmp_path: Path) -> None:
    path = tmp_path / "events.jsonl"
    valid = b'{"sequence":41,"event":"retained"}\n'
    path.write_bytes(b"x" * (4 * 1024 * 1024) + b"\n{malformed}\n" + valid)

    journal = ControlEventJournal(path, history_limit=256, max_bytes=4 * 1024 * 1024)

    sequence, events = journal.snapshot(16)
    assert sequence == 41
    assert events == [{"sequence": 41, "event": "retained"}]


def test_restore_ignores_oversized_rows_and_non_integer_sequences(tmp_path: Path) -> None:
    path = tmp_path / "events.jsonl"
    path.write_text(
        '{"sequence":"7","event":"invalid-sequence"}\n'
        + json.dumps({"sequence": 8, "event": "valid", "padding": "x" * 500})
        + "\n",
        encoding="utf-8",
    )

    journal = ControlEventJournal(path, history_limit=4, max_bytes=128)

    assert journal.snapshot(4) == (0, [])


def test_append_uses_bounded_history_clamped_query_and_truncates_file(tmp_path: Path) -> None:
    path = tmp_path / "events.jsonl"
    journal = ControlEventJournal(path, history_limit=3, max_bytes=1)

    for marker in ("one", "two", "three", "four"):
        journal.append(lambda sequence, marker=marker: _record(sequence, marker=marker))

    sequence, events = journal.snapshot(99)
    assert sequence == 4
    assert [event["event"] for event in events] == ["two", "three", "four"]
    assert journal.snapshot(0) == (4, [events[-1]])
    persisted = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    assert [event["sequence"] for event in persisted] == [2, 3, 4]


def test_unwritable_journal_is_best_effort_and_reports_to_stderr(tmp_path: Path, capsys) -> None:
    parent_file = tmp_path / "not-a-directory"
    parent_file.write_text("occupied", encoding="utf-8")
    journal = ControlEventJournal(parent_file / "events.jsonl", history_limit=4, max_bytes=1024)

    event = journal.append(_record)

    assert event == {"sequence": 1, "event": "event"}
    assert journal.snapshot(4) == (1, [event])
    assert "persistent journal unavailable" in capsys.readouterr().err


def test_concurrent_append_sequence_matches_memory_and_jsonl_order(tmp_path: Path) -> None:
    path = tmp_path / "events.jsonl"
    journal = ControlEventJournal(path, history_limit=256, max_bytes=1024 * 1024)
    returned_sequences: list[int] = []
    sequence_lock = threading.Lock()

    def append_batch(worker: int) -> None:
        for index in range(20):
            event = journal.append(
                lambda sequence, worker=worker, index=index: {
                    "sequence": sequence,
                    "worker": worker,
                    "index": index,
                }
            )
            with sequence_lock:
                returned_sequences.append(event["sequence"])

    workers = [threading.Thread(target=append_batch, args=(worker,)) for worker in range(8)]
    for worker in workers:
        worker.start()
    for worker in workers:
        join(worker)
        assert not worker.is_alive()

    sequence, events = journal.snapshot(256)
    persisted = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    assert sequence == 160
    assert sorted(returned_sequences) == list(range(1, 161))
    assert [event["sequence"] for event in events] == list(range(1, 161))
    assert [event["sequence"] for event in persisted] == list(range(1, 161))
