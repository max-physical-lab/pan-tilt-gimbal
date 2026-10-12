"""Real-time motion control loop and position setpoint writing."""

from __future__ import annotations

import time
from contextlib import contextmanager
from typing import Any

from control_runtime.state_constants import (
    AXES,
    CAN_STATUS_TIMEOUT,
    ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
    EXPERIMENT_CAN_WRITE_TIMEOUT,
    POSITION_CONTROL_SPIN_WINDOW_SECONDS,
    POSITION_ENCODER_TIMEOUT_RETRIES,
    POSITION_SETTLE_FEEDBACK_GRACE_SECONDS,
    POSITION_SPEED_FEEDBACK_INTERVAL_SECONDS,
    POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS,
    SPEED_ACCELERATION,
)
from control_runtime.state_helpers import _next_due_position_speed_axis
from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.errors import CanTimeout, GimbalCanError
from gimbalctl.can.f5_pacer_stream import F5_PACER_REFILL_SECONDS
from gimbalctl.can.owner_runtime import (
    CanOwnerRuntime,
    encoder_poll_write_budget_seconds,
    read_raw_encoder_observation,
    send_position_setpoint,
)
from gimbalctl.can.tx_scheduler import PositionWriteReceipt
from gimbalctl.hardware.gpio import GpioError
from gimbalctl.motion.feedback_cycle import MotionReadbackCycleStatus
from gimbalctl.motion.feedback_cycle_capture import capture_motion_feedback_cycle
from gimbalctl.motion.runtime_model import POSITION_FEEDBACK_INTERVAL_SECONDS, POSITION_KEEPALIVE_SECONDS


class ApiStateMotionLoopMixin:
    """Motion control loop orchestration and position feedback ingestion."""

    def _send_position_setpoint(
        self,
        bus: SlcanBus,
        *,
        node_id: int,
        target_counts: int,
        speed_rpm: int,
        acceleration: int,
        write_timeout: float,
    ) -> PositionWriteReceipt | None:
        """Route current position targets through the shared bounded TX port."""

        return send_position_setpoint(
            bus,
            self.current_can_owner(),
            node_id=node_id,
            target_counts=target_counts,
            speed_rpm=speed_rpm,
            acceleration=acceleration,
            write_timeout=write_timeout,
        )

    def _write_position_setpoints(
        self,
        bus: SlcanBus,
        setpoints: list[Any],
        successfully_sent_nodes: set[int] | None = None,
        attempted_nodes: set[int] | None = None,
    ) -> set[int]:
        """Serialize a complete trajectory tick against retarget and stop."""

        with self._position_setpoint_gate:
            return self._position_command_writer.write_batch(
                bus,
                setpoints,
                write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                successfully_sent_nodes=successfully_sent_nodes,
                attempted_nodes=attempted_nodes,
            )

    def _write_position_setpoint(self, bus: SlcanBus, setpoint: Any) -> bool:
        """Atomically validate, write, and acknowledge one hold F5."""

        return setpoint.node_id in self._write_position_setpoints(bus, [setpoint])

    def _raw_encoder_observation(
        self,
        bus: SlcanBus,
        node_id: int,
        *,
        timeout: float,
        request_next: bool,
    ) -> Any | None:
        """Return the received 0x35 sample and optionally request its successor."""

        # While a stationary capture owns polling, its dedicated producer is
        # the only caller allowed to request the next 0x35 frame. Keep reading
        # the owner's latest sample here so status/velocity snapshots remain
        # useful, but do not create a competing background poll stream.
        request_next = request_next and not self.stationary_capture_reserved()

        return read_raw_encoder_observation(
            bus,
            self.current_can_owner(),
            node_id,
            timeout=timeout,
            request_next=request_next,
            poll_interval_seconds=ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
            poll_write_timeout=min(timeout, EXPERIMENT_CAN_WRITE_TIMEOUT),
        )

    def _ingest_position_encoder_telemetry(
        self,
        owner: CanOwnerRuntime,
        active_axes: set[int],
        sequence_cursors: dict[int, int],
        *,
        stream_generation: int,
    ) -> None:
        """Append bounded new 0x35 observations for currently active axes."""

        for node_id in sorted(active_axes):
            samples = owner.encoder_feedback.samples(
                node_id,
                after_sequence=sequence_cursors[node_id],
                limit=32,
            )
            for sample in samples:
                if sample.sequence <= sequence_cursors[node_id]:
                    continue
                with self._position_setpoint_gate:
                    self.motion_runtime.record_motion_encoder_telemetry(
                        node_id,
                        sample,
                        stream_generation=stream_generation,
                    )
                sequence_cursors[node_id] = sample.sequence

    def _motion_control_loop(self) -> None:
        """Stream jerk-limited F5 targets from the Pi, never from the browser.

        With an F5 pacer attached, each pass plans the frames due within the
        pacer horizon and the child emits them on an exact grid; the pass's
        own timing no longer reaches the wire. Without one, each pass writes
        one planned tick itself (write first, then plan the next).
        """

        stream = self._f5_stream
        last_paced = False
        last_step_at: float | None = None
        next_deadline = time.monotonic()
        last_feedback_at = {node_id: 0.0 for node_id in AXES}
        last_encoder_owner: object = object()
        encoder_stream_generation = 0
        last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
        pending_speed_feedback: tuple[int, float] | None = None
        prepared_setpoints: list[Any] | None = None
        feedback_failing_since: dict[int, float] = {}
        while not self._motion_control_stop.is_set():
            period_seconds = self.motion_runtime.update_period_seconds
            owner = self.current_can_owner()
            if owner is not last_encoder_owner:
                last_encoder_owner = owner
                encoder_stream_generation += 1
                last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
            self._bind_f5_stream()
            paced = stream.bound
            if paced != last_paced:
                # Never carry an inline plan across a paced stretch, or back.
                last_paced = paced
                prepared_setpoints = None
                last_step_at = None
            # Paced passes only refill the pacer's horizon, so they must come
            # often enough to keep it full even at low update rates.
            pass_period = min(period_seconds, F5_PACER_REFILL_SECONDS) if paced else period_seconds
            if not self.motion_runtime.has_active_motion() and not stream.has_inflight():
                stream.reset_grid()
                last_step_at = None
                prepared_setpoints = None
                pending_speed_feedback = None
                if owner is not None and owner.running:
                    # Do not backfill idle-time telemetry into a later motion
                    # trace; retain only the RX sequence as the next cursor.
                    for node_id in AXES:
                        sample = owner.encoder_feedback.latest(node_id)
                        if sample is not None:
                            last_encoder_sample_sequence[node_id] = max(
                                last_encoder_sample_sequence[node_id],
                                sample.sequence,
                            )
                self._motion_control_stop.wait(0.01)
                next_deadline = time.monotonic()
                continue

            now = time.monotonic()
            if now < next_deadline:
                remaining = next_deadline - now
                if paced:
                    # The pacer meets the wire deadlines; a pass only has to
                    # refill the horizon, so it never spins.
                    self._motion_control_stop.wait(remaining)
                elif remaining > POSITION_CONTROL_SPIN_WINDOW_SECONDS:
                    self._motion_control_stop.wait(
                        remaining - POSITION_CONTROL_SPIN_WINDOW_SECONDS
                    )
                else:
                    # Condition waits at sub-millisecond periods add scheduler
                    # jitter. Sleep most of the interval, then spin briefly so
                    # the sole CAN writer meets high-rate F5 deadlines without
                    # turning the entire control period into a busy loop.
                    while (
                        not self._motion_control_stop.is_set()
                        and time.monotonic() < next_deadline
                    ):
                        pass
                continue
            if not paced:
                # Paced grid slots are accounted by the stream when planned.
                lateness = now - next_deadline
                if lateness >= period_seconds:
                    missed = int(lateness / period_seconds)
                    self.motion_runtime.note_missed_deadline(max(1, missed))
                    next_deadline += missed * period_seconds
                self.motion_runtime.note_scheduled_tick()

            if self._control_priority.is_set():
                if not paced:
                    self.motion_runtime.note_busy_tick()
                next_deadline = time.monotonic() + pass_period
                continue
            if not self.io_lock.acquire(blocking=False):
                if not paced:
                    self.motion_runtime.note_busy_tick()
                next_deadline = time.monotonic() + pass_period
                continue

            setpoints = []
            successfully_sent_nodes: set[int] = set()
            attempted_nodes: set[int] = set()
            try:
                motor_power_on, motor_power_error = self._motion_motor_power_state()
                if motor_power_on is not True:
                    # Stop emission before anything else: queued frames were
                    # planned for powered drives.
                    self._fence_f5_stream()
                    failed_axes = [node_id for node_id in AXES if self.motion_runtime.has_active_motion(node_id)]
                    for node_id in failed_axes:
                        with self._position_setpoint_gate:
                            self.motion_runtime.fail(
                                node_id,
                                motor_power_error or "GPIO17 motor power became unavailable",
                            )
                    if not failed_axes:
                        continue
                    self._record_event(
                        "planned_position_fault",
                        source="position_controller",
                        reason=(
                            "motor_power_unavailable_during_motion"
                            if motor_power_on is False
                            else "motor_power_observation_unavailable_during_motion"
                        ),
                        details={"error": motor_power_error},
                    )
                    continue

                with self.bus_session() as bus:
                    now = time.monotonic()
                    if self.motion_runtime.has_trajectory_in_progress():
                        # The first paced stream on a (re)opened bus starts
                        # its pacer child; other sessions never wait for one.
                        self._can_session.ensure_pacer()
                    # Opening the session may have replaced the bus and pacer.
                    self._bind_f5_stream()
                    if stream.bound != last_paced:
                        paced = last_paced = stream.bound
                        prepared_setpoints = None
                        last_step_at = None
                    if paced:
                        setpoints = self._advance_paced_f5_stream(period_seconds)
                        attempted_nodes.update(point.node_id for point in setpoints)
                    elif prepared_setpoints is None:
                        # First tick of a motion: nothing was planned ahead.
                        dt = (
                            period_seconds
                            if last_step_at is None
                            else min(0.05, max(period_seconds, now - last_step_at))
                        )
                        with self._position_setpoint_gate:
                            setpoints = self.motion_runtime.step(dt, now=now)
                        last_step_at = now
                    else:
                        setpoints = prepared_setpoints
                        prepared_setpoints = None
                    if not paced:
                        # Write first. Every other step of this tick releases
                        # and re-waits for the GIL behind the HTTP and RX
                        # threads; run before the write, they made F5 intervals
                        # irregular (p90 3.4 ms, max 9 ms at 500 Hz), and each
                        # long interval holds a stale speed field while the
                        # path accelerates. The writer still drops setpoints
                        # whose generation changed (stop, cancel, retarget)
                        # since they were planned.
                        self._write_position_setpoints(
                            bus,
                            setpoints,
                            successfully_sent_nodes,
                            attempted_nodes,
                        )
                    # Record telemetry received before this tick's write. It is
                    # for analysis only and is not used as planner feedback.
                    owner = self.current_can_owner()
                    if owner is not last_encoder_owner:
                        last_encoder_owner = owner
                        encoder_stream_generation += 1
                        last_encoder_sample_sequence = {node_id: 0 for node_id in AXES}
                    owner_ready = owner is not None and owner.bus is bus and owner.running
                    axes_before_tick = set(self.motion_runtime.axes_in_trajectory())
                    axes_before_tick.update(self.motion_runtime.axes_awaiting_feedback())
                    if owner_ready:
                        owner.record_motion_tick_snapshot(
                            axes_before_tick,
                            observed_at_monotonic=now,
                        )
                        self._check_can_rx_alive(owner)
                        self._ingest_position_encoder_telemetry(
                            owner,
                            axes_before_tick,
                            last_encoder_sample_sequence,
                            stream_generation=encoder_stream_generation,
                        )

                    awaiting_feedback = self.motion_runtime.axes_awaiting_feedback()
                    feedback_axes = set(self.motion_runtime.axes_in_trajectory())
                    feedback_axes.update(awaiting_feedback)

                    # Poll after the newest F5 writes. 0x35 requests have one
                    # in-flight slot per axis. Poll writes are low priority and
                    # receive only a fraction of the slack before the next F5.
                    # If the budget is exhausted, skip/coalesce the query.
                    if owner is not None and owner.bus is bus and owner.running and feedback_axes:
                        poll_budget_started_at = time.monotonic()
                        seconds_until_next_tick = max(
                            0.0,
                            next_deadline + period_seconds - poll_budget_started_at,
                        )
                        poll_write_budget = encoder_poll_write_budget_seconds(
                            motion_period_seconds=period_seconds,
                            seconds_until_next_tick=seconds_until_next_tick,
                            due_axis_count=len(feedback_axes),
                        )
                        if poll_write_budget > 0:
                            poll_batch_deadline = (
                                poll_budget_started_at + poll_write_budget * len(feedback_axes)
                            )
                            for node_id in sorted(feedback_axes):
                                axis_deadline = min(
                                    poll_batch_deadline,
                                    time.monotonic() + min(
                                        EXPERIMENT_CAN_WRITE_TIMEOUT,
                                        poll_write_budget,
                                    ),
                                )
                                try:
                                    owner.request_encoder_poll_if_due(
                                        node_id,
                                        interval_seconds=ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS,
                                        write_timeout=min(
                                            EXPERIMENT_CAN_WRITE_TIMEOUT,
                                            poll_write_budget,
                                        ),
                                        deadline_monotonic=axis_deadline,
                                    )
                                except (GimbalCanError, OSError, TimeoutError, ValueError):
                                    # F5 remains authoritative; polling is best effort.
                                    continue

                    # Service the previous 0x32 request without waiting. The
                    # trajectory writer must never spend a 50 ms response
                    # timeout inside its 10 ms F5 update loop.
                    if pending_speed_feedback is not None:
                        node_id, requested_at = pending_speed_feedback
                        sampled_at = time.monotonic()
                        try:
                            speed = bus.poll_speed_readback(node_id)
                        except (GimbalCanError, OSError, TimeoutError, ValueError) as exc:
                            self._position_speed_feedback_at[node_id] = sampled_at
                            self.motion_runtime.record_speed_readback_error(
                                node_id,
                                error=f"{type(exc).__name__}: {exc}",
                                now=sampled_at,
                                request_started_at=requested_at,
                            )
                            pending_speed_feedback = None
                        else:
                            if speed is not None:
                                self._position_speed_feedback_at[node_id] = sampled_at
                                self.motion_runtime.record_speed_readback(
                                    node_id,
                                    speed_rpm=int(speed.rpm),
                                    now=sampled_at,
                                    request_started_at=requested_at,
                                )
                                pending_speed_feedback = None
                            elif sampled_at - requested_at >= POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS:
                                self._position_speed_feedback_at[node_id] = sampled_at
                                self.motion_runtime.record_speed_readback_error(
                                    node_id,
                                    error=(
                                        "CanTimeout: no speed response from CAN "
                                        f"ID 0x{node_id:03x} within "
                                        f"{POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS:g}s"
                                    ),
                                    now=sampled_at,
                                    request_started_at=requested_at,
                                )
                                pending_speed_feedback = None

                    # Paced frames still queued are the path's last targets on
                    # their way to the drive: no endpoint readback or hold for
                    # that axis until its final receipt arrived.
                    draining = stream.inflight_nodes
                    feedback_reads_allowed = (
                        not self.motion_runtime.has_trajectory_in_progress()
                        and pending_speed_feedback is None
                        and not draining
                    )

                    for node_id in awaiting_feedback:
                        if not self.motion_runtime.has_active_motion(node_id) or node_id in draining:
                            continue
                        # A full axis snapshot here cost ~23 % of the 500 Hz loop.
                        send_age = self.motion_runtime.last_send_age_seconds(node_id, now=time.monotonic())
                        feedback_due = now - last_feedback_at[node_id] >= POSITION_FEEDBACK_INTERVAL_SECONDS
                        keepalive_due = send_age is None or send_age >= POSITION_KEEPALIVE_SECONDS
                        if keepalive_due:
                            hold = self.motion_runtime.hold_setpoint(node_id)
                            if hold is not None:
                                self._write_position_setpoint(bus, hold)
                        if feedback_due and feedback_reads_allowed:
                            owner = self.current_can_owner()
                            owner_id = str(
                                getattr(owner, "instance_id", self.runtime_identity["process_instance_id"])
                            )
                            try:
                                coordinate, speed, readback_cycle = capture_motion_feedback_cycle(
                                    self.motion_runtime,
                                    bus,
                                    node_id,
                                    owner_instance_id=owner_id,
                                    timeout_seconds=CAN_STATUS_TIMEOUT,
                                    encoder_timeout_retries=POSITION_ENCODER_TIMEOUT_RETRIES,
                                )
                            except CanTimeout as exc:
                                failing_since = feedback_failing_since.setdefault(node_id, now)
                                if now - failing_since >= POSITION_SETTLE_FEEDBACK_GRACE_SECONDS:
                                    raise
                                last_feedback_at[node_id] = now
                                self._record_event(
                                    "planned_position_feedback_retrying",
                                    source="position_controller",
                                    reason="endpoint_readback_silent_holding_target",
                                    details={"node_id": node_id, "error": str(exc)},
                                )
                                continue
                            feedback_failing_since.pop(node_id, None)
                            if coordinate.request_attempts > 1:
                                self._record_event(
                                    "planned_position_encoder_feedback_retry_succeeded",
                                    source="position_controller",
                                    reason="first_encoder_feedback_request_had_no_reply",
                                    details={
                                        "node_id": node_id,
                                        "request_attempts": coordinate.request_attempts,
                                    },
                                )
                            last_feedback_at[node_id] = time.monotonic_ns() / 1_000_000_000
                            with self._position_setpoint_gate:
                                self.motion_runtime.update_feedback(
                                    node_id,
                                    coordinate_counts=coordinate.axis,
                                    speed_rpm=int(speed.rpm),
                                    now=last_feedback_at[node_id],
                                    readback_cycle=(
                                        readback_cycle
                                        if readback_cycle.status is MotionReadbackCycleStatus.COMPLETE
                                        else None
                                    ),
                                )

                    # Poll drive speed at 10 Hz per active axis, but do not
                    # wait in this loop for its reply. Other synchronous
                    # endpoint feedback starts only after this request resolves.
                    if pending_speed_feedback is None:
                        feedback_now = time.monotonic()
                        due_axes = [
                            node_id
                            for node_id in self.motion_runtime.axes_in_trajectory()
                            if feedback_now - self._position_speed_feedback_at[node_id]
                            >= POSITION_SPEED_FEEDBACK_INTERVAL_SECONDS
                        ]
                        node_id = _next_due_position_speed_axis(
                            due_axes,
                            self._last_position_speed_feedback_axis,
                        )
                        if node_id is not None:
                            self._last_position_speed_feedback_axis = node_id
                            try:
                                requested_at = bus.start_speed_readback(
                                    node_id,
                                    write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                                )
                            except (GimbalCanError, OSError, TimeoutError, ValueError) as exc:
                                self._position_speed_feedback_at[node_id] = feedback_now
                                self.motion_runtime.record_speed_readback_error(
                                    node_id,
                                    error=f"{type(exc).__name__}: {exc}",
                                    now=feedback_now,
                                )
                            else:
                                self._position_speed_feedback_at[node_id] = requested_at
                                pending_speed_feedback = (node_id, requested_at)

                    # Plan the next tick for its scheduled deadline so that
                    # tick starts with the write.
                    if not paced and self.motion_runtime.has_active_motion():
                        step_at = max(next_deadline + period_seconds, time.monotonic())
                        dt = min(0.05, max(period_seconds, step_at - last_step_at))
                        with self._position_setpoint_gate:
                            prepared_setpoints = self.motion_runtime.step(dt, now=step_at)
                        last_step_at = step_at
            except (GimbalCanError, GpioError, OSError, TimeoutError, ValueError) as exc:
                prepared_setpoints = None
                error = f"{type(exc).__name__}: {exc}"
                if paced:
                    # Queued frames of every streaming axis are now unconfirmed
                    # (each F6 below fences its own node's queue).
                    failed_nodes = [
                        node_id
                        for node_id in AXES
                        if self.motion_runtime.has_active_motion(node_id) or node_id in stream.inflight_nodes
                    ]
                else:
                    failed_nodes = [point.node_id for point in setpoints]
                    if not failed_nodes:
                        failed_nodes = self.motion_runtime.axes_awaiting_feedback()
                for node_id in set(failed_nodes) - successfully_sent_nodes - attempted_nodes:
                    with self._position_setpoint_gate:
                        self.motion_runtime.note_write_error(node_id)
                for node_id in set(failed_nodes):
                    with self._position_setpoint_gate:
                        self.motion_runtime.fail(node_id, error)
                    try:
                        with self.bus_session() as bus:
                            bus.send_speed(
                                node_id,
                                speed_rpm=0,
                                clockwise=False,
                                acceleration=SPEED_ACCELERATION,
                                write_timeout=EXPERIMENT_CAN_WRITE_TIMEOUT,
                            )
                    except (GimbalCanError, OSError, TimeoutError, ValueError):
                        self._drop_dead_bus(swallow=True)
                self._mark_can_failure(error)
                self._record_event(
                    "planned_position_fault",
                    source="position_controller",
                    reason="can_position_update_failed",
                    details={"nodes": sorted(set(failed_nodes)), "error": error},
                )
            finally:
                self.io_lock.release()

            next_deadline += pass_period
            now = time.monotonic()
            if next_deadline <= now:
                skipped = int((now - next_deadline) / pass_period) + 1
                if not paced:
                    self.motion_runtime.note_missed_deadline(skipped)
                next_deadline += skipped * pass_period

    @contextmanager
    def _control_command(self):
        """Give explicit motion commands priority over background telemetry."""

        self._control_priority.set()
        try:
            yield
        finally:
            self._control_priority.clear()
