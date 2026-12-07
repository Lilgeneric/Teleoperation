#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/activate_quest.sh"
set -u
# Help and offline parameter review must not connect ADB, change headset power
# behavior, open CAN, or send a target, even when --execute is also present.
for argument in "$@"; do
  case "$argument" in
    --help|-h|--print-config) exec python "$root/scripts/nero_safe_teleop.py" "$@" ;;
  esac
done
if [[ -e "$root/.state/stop_live" ]]; then
  echo "停止标志仍存在。确认现场就绪后由操作员明确清除 $root/.state/stop_live 再启动。" >&2
  exit 2
fi
# Fail invalid settings before touching either device.
python "$root/scripts/nero_safe_teleop.py" "$@" --print-config >/dev/null
# Reject a known collision before touching Quest or CAN.
for argument in "$@"; do
  if [[ "$argument" == --execute ]]; then
    python - "$root" "$@" <<'PY_INHIBIT'
import json,sys
from pathlib import Path
root=Path(sys.argv[1]); args=sys.argv[2:]
sys.path.insert(0,str(root/'scripts'))
from nero_faults import motion_inhibit_reason
channel='can1'
for i,arg in enumerate(args):
    if arg=='--channel' and i+1<len(args): channel=args[i+1]
    elif arg.startswith('--channel='): channel=arg.split('=',1)[1]
reason=motion_inhibit_reason(json.loads((root/'config/live_site.json').read_text()),channel)
if reason:
    sys.exit(f'该通道已暂停运动：{channel}: {reason}；请先完成现场恢复，不要直接重试。')
PY_INHIBIT
    break
  fi
done
# Check CAN before ADB/app startup; never open a DOWN socket or enable motors.
python "$root/scripts/check_can_transport.py" "$@"
python3 "$root/scripts/connect_quest_wifi.py"
QUEST_IP="$(python3 - "$root/config/quest_wifi.json" <<'PY'
import json,sys
print(json.load(open(sys.argv[1]))['ip'])
PY
)"
export QUEST_IP
exec python "$root/scripts/nero_safe_teleop.py" "$@"
