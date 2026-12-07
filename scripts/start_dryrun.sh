#!/usr/bin/env bash
set -e
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/activate_quest.sh"
python - <<'CHECK_QUEST'
import subprocess,os,sys
from pathlib import Path
root=Path(os.environ['TELEOP_ROOT'])
output=subprocess.check_output([str(root/'scripts/adb.sh'),'devices'],text=True)
lines=[line.split() for line in output.splitlines()[1:] if line.strip()]
quest_ip=os.environ.get('QUEST_IP','').strip()
if quest_ip:
    import ipaddress
    try:
        ipaddress.IPv4Address(quest_ip)
    except ipaddress.AddressValueError:
        print('QUEST_IP 必须是 Quest 的 IPv4 地址，不包含端口。',file=sys.stderr)
        raise SystemExit(2)
    endpoint=quest_ip+':5555'
    ready=any(len(line)>1 and line[0]==endpoint and line[1]=='device' for line in lines)
    hint='Quest 无线 ADB 未就绪：先执行 '+str(root/'scripts/adb.sh')+' connect '+endpoint
else:
    ready=any(len(line)>1 and line[1]=='device' and '.' not in line[0] and ':' not in line[0] for line in lines)
    hint='Quest USB 未授权或未连接：请在头显中允许本机 USB 调试；无线连接须设置 QUEST_IP。'
if not ready:
    print(hint,file=sys.stderr)
    raise SystemExit(2)
for name in ['can0','can1']:
    flags=Path('/sys/class/net')/name/'flags'
    if not flags.exists() or not int(flags.read_text().strip(),16)&1:
        print('CAN 未就绪：sudo bash '+str(root/'scripts/configure_can.sh')+' can0 can1',file=sys.stderr)
        raise SystemExit(2)
CHECK_QUEST
"$root/scripts/check_connection.sh" --channels can0 can1 --duration 1
exec ros2 launch oculus_reader teleop_nero_dryrun.launch.py "$@"
