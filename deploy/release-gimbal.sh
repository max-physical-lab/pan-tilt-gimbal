#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# status is a read-only runtime query; all other operations keep the existing
# manifest/preflight/apply/rollback gates enforced by gimbal_release.py.
exec uv run --no-project --python 3.13 python "$repo_root/tools/release/gimbal_release.py" "$@"
