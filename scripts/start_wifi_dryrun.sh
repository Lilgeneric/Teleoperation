#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 "$root/scripts/connect_quest_wifi.py"
QUEST_IP="$(python3 - "$root/config/quest_wifi.json" <<'PY'
import json,sys
print(json.load(open(sys.argv[1]))['ip'])
PY
)"
export QUEST_IP
exec "$root/scripts/start_dryrun.sh" "$@"
