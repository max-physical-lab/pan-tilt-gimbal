#!/usr/bin/env python3
"""Pi-side SERVO42D CAN probe and deliberately explicit motion tool."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.can.bus import SlcanBus, find_canable_channel  # noqa: E402
from gimbalctl.can.codec import counts_for_degrees, encoder_delta  # noqa: E402
from gimbalctl.can.errors import GimbalCanError  # noqa: E402
from gimbalctl.can.frames import (  # noqa: E402
    DEFAULT_CAN_BITRATE,
    DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
    DEFAULT_SERIAL_BAUD,
)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default=None, help="CANable SLCAN device path")
    parser.add_argument("--serial-baud", type=int, default=DEFAULT_SERIAL_BAUD)
    parser.add_argument("--can-bitrate", type=int, default=DEFAULT_CAN_BITRATE)
    sub = parser.add_subparsers(dest="command", required=True)

    status = sub.add_parser("status", help="read encoder values without motion")
    status.add_argument("--node-id", type=lambda x: int(x, 0), action="append", default=[1, 2])
    status.add_argument("--timeout", type=float, default=0.25)

    scan = sub.add_parser("scan", help="inspect one CAN ID for duplicate responders")
    scan.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    scan.add_argument("--timeout", type=float, default=0.25)

    error = sub.add_parser("error", help="read one driver's position error without motion")
    error.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    error.add_argument("--timeout", type=float, default=0.6)

    move = sub.add_parser("move", help="move one axis after an ID-collision safety check")
    move.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    move.add_argument("--degrees", type=float)
    move.add_argument("--counts", type=int)
    move.add_argument("--speed-rpm", type=int, default=30)
    move.add_argument("--acceleration", type=int, default=32)
    move.add_argument("--timeout", type=float, default=5.0)
    move.add_argument("--execute", action="store_true", help="required acknowledgement for motion")

    stop = sub.add_parser("stop", help="send the MKS position-mode stop command")
    stop.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    stop.add_argument("--acceleration", type=int, default=0)

    set_id = sub.add_parser("set-id", help="persist one driver's CAN ID")
    set_id.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    set_id.add_argument("--new-node-id", type=lambda x: int(x, 0), required=True)
    set_id.add_argument("--execute", action="store_true", help="required acknowledgement for persistent write")

    response = sub.add_parser(
        "set-response",
        help="persist whether F4/F5/F6 motion commands are acknowledged (0x8C)",
    )
    response.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    response.add_argument(
        "--mode",
        choices=("none", "ack", "ack-and-completion"),
        required=True,
        help="none: no motion replies (high-rate F5 streams); ack-and-completion is the factory default",
    )
    response.add_argument("--execute", action="store_true", help="required acknowledgement for persistent write")

    mode = sub.add_parser("set-mode", help="persist one driver's work mode")
    mode.add_argument("--node-id", type=lambda x: int(x, 0), required=True)
    mode.add_argument("--mode", type=int, default=5, help="5 = SR_vFOC serial closed-loop")
    mode.add_argument("--execute", action="store_true", help="required acknowledgement for persistent write")

    return parser


def _json(payload: object) -> None:
    print(json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True))


def _reading_payload(reading: object) -> dict[str, object]:
    return {
        "node_id": reading.node_id,
        "axis_counts": reading.axis,
        "motor_degrees": reading.motor_degrees,
        "raw_frame": {
            "can_id": reading.raw_frame.arbitration_id,
            "data": reading.raw_frame.data.hex(),
        },
    }


def main() -> int:
    args = _parser().parse_args()
    channel = args.channel or find_canable_channel()
    try:
        with SlcanBus(
            channel,
            serial_baud=args.serial_baud,
            can_bitrate=args.can_bitrate,
        ) as bus:
            if args.command == "status":
                rows = []
                for node_id in args.node_id:
                    readings = bus.scan_encoder(node_id, timeout=args.timeout)
                    rows.append(
                        {
                            "node_id": node_id,
                            "responders": [_reading_payload(reading) for reading in readings],
                            "collision": len(readings) > 1,
                        }
                    )
                _json({"status": "ok", "channel": channel, "axes": rows})
                return 0

            if args.command == "scan":
                readings = bus.scan_encoder(args.node_id, timeout=args.timeout)
                _json(
                    {
                        "status": "ok",
                        "node_id": args.node_id,
                        "responders": [_reading_payload(reading) for reading in readings],
                        "collision": len(readings) > 1,
                    }
                )
                return 0

            if args.command == "error":
                angle_error = bus.read_angle_error(args.node_id, timeout=args.timeout)
                _json(
                    {
                        "status": "ok",
                        "node_id": args.node_id,
                        "angle_error_degrees": angle_error,
                    }
                )
                return 0

            if args.command == "stop":
                statuses = bus.stop(args.node_id, acceleration=args.acceleration)
                _json({"status": "ok", "node_id": args.node_id, "ack_statuses": statuses})
                return 0

            if args.command == "set-id":
                if not args.execute:
                    raise ValueError("persistent CAN-ID change is blocked unless --execute is supplied")
                statuses = bus.set_can_id(args.node_id, args.new_node_id)
                _json(
                    {
                        "status": "ok",
                        "old_node_id": args.node_id,
                        "new_node_id": args.new_node_id,
                        "ack_statuses": statuses,
                    }
                )
                return 0

            if args.command == "set-response":
                if not args.execute:
                    raise ValueError("persistent response-mode change is blocked unless --execute is supplied")
                acknowledge = args.mode != "none"
                report_completion = args.mode == "ack-and-completion"
                statuses = bus.set_response_mode(
                    args.node_id, acknowledge=acknowledge, report_completion=report_completion
                )
                readback = bus.read_response_mode(args.node_id)
                _json(
                    {
                        "status": "ok" if readback == (acknowledge, report_completion) else "readback_mismatch",
                        "node_id": args.node_id,
                        "requested_mode": args.mode,
                        "ack_statuses": statuses,
                        "readback": {"acknowledge": readback[0], "report_completion": readback[1]},
                    }
                )
                return 0

            if args.command == "set-mode":
                if not args.execute:
                    raise ValueError("persistent work-mode change is blocked unless --execute is supplied")
                statuses = bus.set_mode(args.node_id, mode=args.mode)
                _json(
                    {
                        "status": "ok",
                        "node_id": args.node_id,
                        "mode": args.mode,
                        "ack_statuses": statuses,
                    }
                )
                return 0

            if args.command == "move":
                if (args.degrees is None) == (args.counts is None):
                    raise ValueError("provide exactly one of --degrees or --counts")
                if not args.execute:
                    raise ValueError("motion is blocked unless --execute is supplied")
                counts = (
                    args.counts
                    if args.counts is not None
                    else counts_for_degrees(
                        args.degrees,
                        counts_per_revolution=DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
                    )
                )
                before = bus.read_encoder(args.node_id, timeout=0.6)
                before_error = bus.read_angle_error(args.node_id, timeout=0.6)
                acknowledged, _ = bus.read_response_mode(args.node_id)
                try:
                    ack_statuses = bus.move_relative(
                        args.node_id,
                        counts=counts,
                        speed_rpm=args.speed_rpm,
                        acceleration=args.acceleration,
                        timeout=args.timeout,
                        require_acknowledgement=acknowledged,
                    )
                except GimbalCanError as error:
                    _json(
                        {
                            "status": "motion_outcome_unknown",
                            "node_id": args.node_id,
                            "requested_counts": counts,
                            "before": _reading_payload(before),
                            "before_angle_error_degrees": before_error,
                            "error": type(error).__name__,
                            "message": str(error),
                            "recovery": "read_status_before_any_retry",
                        }
                    )
                    return 3
                time.sleep(0.2)
                try:
                    after = bus.read_encoder(args.node_id, timeout=0.6)
                    after_error = bus.read_angle_error(args.node_id, timeout=0.6)
                except GimbalCanError as error:
                    _json(
                        {
                            "status": "motion_sent_readback_failed",
                            "node_id": args.node_id,
                            "requested_counts": counts,
                            "before": _reading_payload(before),
                            "before_angle_error_degrees": before_error,
                            "error": type(error).__name__,
                            "message": str(error),
                            "recovery": "read_status_before_any_retry",
                        }
                    )
                    return 4
                _json(
                    {
                        "status": "ok",
                        "node_id": args.node_id,
                        "requested_counts": counts,
                        "requested_degrees_motor_shaft": counts * 360.0 / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
                        "ack_statuses": ack_statuses,
                        "before": _reading_payload(before),
                        "before_angle_error_degrees": before_error,
                        "after": _reading_payload(after),
                        "after_angle_error_degrees": after_error,
                        "observed_delta_counts": encoder_delta(before, after),
                        "observed_delta_degrees_motor_shaft": encoder_delta(before, after)
                        * 360.0
                        / DEFAULT_ENCODER_COUNTS_PER_REVOLUTION,
                    }
                )
                return 0
    except (GimbalCanError, OSError, ValueError) as error:
        _json({"status": "blocked", "error": type(error).__name__, "message": str(error)})
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
