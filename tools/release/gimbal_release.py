#!/usr/bin/env python3
"""Plan and gate manifest-bound Pan-Tilt Gimbal releases."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

if __package__:
    from . import status as gimbal_release_status
else:
    import status as gimbal_release_status

if __package__:
    from .release_apply import apply_release
    from .release_helpers import ReleaseError, _print_json
    from .release_manifest import build_manifest, load_manifest
    from .release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
    )
    from .release_recovery import recover_failed_control_runtime_apply
    from .release_rollback import rollback_release
    from .release_verify import verify_release
else:
    from release_apply import apply_release
    from release_helpers import ReleaseError, _print_json
    from release_manifest import build_manifest, load_manifest
    from release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
    )
    from release_recovery import recover_failed_control_runtime_apply
    from release_rollback import rollback_release
    from release_verify import verify_release


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    plan = commands.add_parser("plan", help="create a read-only, commit-pinned release manifest on stdout")
    plan.add_argument("--base", required=True, help="base commit for the candidate file diff")
    plan.add_argument("--commit", default="HEAD", help="candidate commit; defaults to HEAD")
    plan.add_argument(
        "--allow-non-head",
        action="store_true",
        help="allow a non-HEAD candidate for read-only review; apply will still refuse it",
    )
    plan.add_argument(
        "--component",
        action="append",
        dest="components",
        help="select the single changed, supported runtime component to preflight/apply (repeat is refused)",
    )

    status = commands.add_parser("status", help="read-only Lyra runtime inventory compared with a Git commit")
    status.add_argument("--compare", required=True, help="commit to compare with each component's running release")
    status.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    status.add_argument("--verbose", action="store_true", help="show release ids, process times, services and file hashes")

    apply = commands.add_parser("apply", help="apply a saved, preflighted manifest through its allowlisted deployer")
    apply.add_argument("--manifest", type=Path, required=True)
    apply.add_argument("--preflight", type=Path, required=True)
    apply.add_argument("--receipt", type=Path, required=True)

    verify = commands.add_parser("verify", help="read-only service and running-process verification")
    verify.add_argument("--manifest", type=Path, required=True)
    verify.add_argument(
        "--preflight",
        action="store_true",
        help="emit a fresh, read-only preflight receipt for a later apply",
    )

    rollback = commands.add_parser("rollback", help="request rollback using an explicit recorded release receipt")
    rollback.add_argument("--receipt", type=Path, required=True)

    recover = commands.add_parser(
        "recover", help="restore the exact previous control-runtime release after the known failed apply"
    )
    recover.add_argument("--manifest", type=Path, required=True)
    recover.add_argument("--receipt", type=Path, help="local recovery evidence path; defaults beside the manifest")
    return parser


def main(argv: list[str] | None = None, *, root: Path | None = None) -> int:
    if sys.version_info[:2] != (3, 13):
        print("gimbal release CLI requires Python 3.13.", file=sys.stderr)
        return 2
    root = (root or Path(__file__).resolve().parents[2]).resolve()
    args = build_parser().parse_args(argv)
    try:
        if args.command == "plan":
            if args.components and len(args.components) != 1:
                raise ReleaseError("Exactly one --component may be selected; multi-component apply is unsupported.")
            manifest = build_manifest(
                root,
                args.base,
                args.commit,
                allow_non_head=args.allow_non_head,
                selected_component=args.components[0] if args.components else None,
            )
            _print_json(manifest)
            return 0
        if args.command == "status":
            result = gimbal_release_status.collect_runtime_status(
                root,
                args.compare,
                current_artifacts={
                    "tailnet-panel": TAILNET_PANEL_ARTIFACTS,
                    "gimbal-control-runtime": CONTROL_RUNTIME_ARTIFACTS,
                    "imu-observer": IMU_OBSERVER_ARTIFACTS,
                    "fan-control": FAN_CONTROL_ARTIFACTS,
                    "camera-stream": CAMERA_STREAM_ARTIFACTS,
                },
            )
            if args.json:
                _print_json(result)
            else:
                gimbal_release_status.print_status_table(result, verbose=args.verbose)
            return 0
        if args.command == "apply":
            manifest = load_manifest(args.manifest)
            result = apply_release(root, manifest, args.preflight, args.receipt)
            _print_json(result["receipt"])
            deployer_stdout = result.get("deployer_stdout", "")
            if deployer_stdout:
                print(deployer_stdout, end="")
            return 0
        if args.command == "verify":
            manifest = load_manifest(args.manifest)
            result = verify_release(root, manifest, preflight=args.preflight)
            _print_json(result)
            return 0 if result.get("passed") is True else 1
        if args.command == "rollback":
            result = rollback_release(args.receipt, root=root)
            _print_json(result["receipt"])
            deployer_stdout = result.get("deployer_stdout", "")
            if deployer_stdout:
                print(deployer_stdout, end="")
            return 0
        if args.command == "recover":
            result = recover_failed_control_runtime_apply(
                args.manifest, root=root, receipt_path=args.receipt
            )
            _print_json(result["receipt"])
            return 0 if result["receipt"]["status"] == "recovered" else 1
    except (ReleaseError, gimbal_release_status.RuntimeStatusError) as error:
        print(f"Refusing release operation: {error}", file=sys.stderr)
        return 2
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
