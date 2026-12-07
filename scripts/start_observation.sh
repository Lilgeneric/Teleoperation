#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Observation only; executed actions are in the separate audited live log.
export TELEOP_EXTERNAL_CONTROL=1
exec "$root/scripts/start_wifi_dryrun.sh" "$@"
