#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec env -u PYTHONPATH -u PYTHONHOME "$root/.venv/bin/python" "$root/scripts/nero_readonly.py" --query-firmware "$@"
