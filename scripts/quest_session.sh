#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/activate_quest.sh"
exec python "$root/scripts/quest_session.py" "$@"
