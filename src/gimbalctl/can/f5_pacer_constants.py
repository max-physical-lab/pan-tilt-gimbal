"""Configuration constants, timeouts, status codes, and message format specifications for F5 pacer protocol."""

from __future__ import annotations

import struct


# Below the kernel's threaded IRQ handlers (SCHED_FIFO 50), so USB completion
# and timer interrupts still preempt the pacer. The control-runtime release
# drop-in grants exactly this value as LimitRTPRIO.
F5_PACER_SCHED_PRIORITY = 30
# How far ahead the API plans stream frames: the longest API stall the stream
# absorbs without a missed slot, and the extra latency of a planner stop or
# retarget (an emergency F6 stop is not delayed: it fences the queue). Control
# passes stretch to 15-38 ms on Lyra when HTTP/status threads hold the GIL
# (12 and 20 ms horizons both left holes), so 50 ms. Frames planned this far
# ahead are still the trajectory's past; the feedforward lead is independent.
F5_PACER_PLAN_AHEAD_SECONDS = 0.050
# The first frame of a stream is due this long after it is planned.
F5_PACER_FIRST_FRAME_MARGIN_SECONDS = 0.001
# The child stops sleeping this long before a deadline and spins to it.
F5_PACER_SPIN_SECONDS = 0.0002
F5_PACER_START_TIMEOUT_SECONDS = 5.0
F5_PACER_STOP_TIMEOUT_SECONDS = 0.5
# A request the child has not answered this long after its deadline means the
# child is wedged; the parent kills it and fails the transport. The child itself
# refuses a relayed write past its deadline, so a late answer is still correct;
# the grace only has to outlast parent-side stalls (GC pauses and GIL waits of
# 50-60 ms were observed on Lyra) by a wide margin.
F5_PACER_REPLY_GRACE_SECONDS = 1.0
# Upper bound for one complete write in the child (same budget as the API's
# synchronous CAN writes).
F5_PACER_WRITE_TIMEOUT_SECONDS = 0.02
# Slot polling (encoder_poll_hz): the encoder query of a slot is submitted with the slot's F5 frames and this much
# later than their deadline. 0 keeps it in the same os.write, right behind the slot's F5 frames; a positive offset
# moves it into its own later write (the knob for shifting a servo's reply away from the next F5 frame).
F5_PACER_POLL_OFFSET_NS = 0
F5_PACER_LATENESS_WINDOW = 2048
F5_PACER_MODULE = "gimbalctl.can.f5_pacer"
_CLOSED_REASON = "pacer closed"

READ_ONLY_OPCODES = frozenset({0x00, 0x01, *range(0x30, 0x40)})

FENCE_NONE = 0
FENCE_ALL = 255

STATUS_SENT = 0
STATUS_FENCED = 1
STATUS_ERROR = 2
STATUS_EXPIRED = 3
STATUS_NAMES = {
    STATUS_SENT: "sent",
    STATUS_FENCED: "fenced",
    STATUS_ERROR: "error",
    STATUS_EXPIRED: "expired",
}

# What a scheduled frame is. Both leave the child the same way; the parent keeps their counters, tickets and
# receipts apart: ``frames_*`` count F5 only, a poll has its own ``polls_*``.
KIND_F5 = 0
KIND_POLL = 1
FRAME_KINDS = frozenset({KIND_F5, KIND_POLL})

MSG_SCHEDULE = 1
MSG_WRITE = 2
MSG_FENCE = 3
MSG_SHUTDOWN = 4
MSG_HELLO = 101
MSG_RECEIPTS = 102
MSG_REPLY = 103

_LENGTH = struct.Struct("<I")
_TYPE = struct.Struct("<B")
_SCHEDULE_HEADER = struct.Struct("<BH")
_SCHEDULE_ENTRY = struct.Struct("<QBBqB")  # frame id, node id, kind, deadline ns, payload length
_WRITE = struct.Struct("<BQBqB")
_FENCE = struct.Struct("<BQB")
_SHUTDOWN = struct.Struct("<BQ")
_HELLO = struct.Struct("<Biiii")
_RECEIPTS_HEADER = struct.Struct("<BH")
_RECEIPT = struct.Struct("<QBBqqiB")  # frame id, node id, status, write start ns, write end ns, errno, kind
_REPLY = struct.Struct("<BQBqqi")
_MAX_MESSAGE_BYTES = 1 << 16
