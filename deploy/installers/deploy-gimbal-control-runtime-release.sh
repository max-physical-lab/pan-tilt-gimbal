#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec uv run --no-project --python 3.13 python "${repo_root}/tools/release/deploy_control_runtime.py" "$@"
