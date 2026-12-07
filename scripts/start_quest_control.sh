#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
channel=can1
duration=120
workspace_mm=100
headset_mode=desktop
execute=false
print_config=false
extra_args=()
while (($#)); do
  case "$1" in
    --channel|--duration|--workspace-mm|--headset-mode)
      [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
      case "$1" in
        --channel) channel="$2" ;;
        --duration) duration="$2" ;;
        --workspace-mm) workspace_mm="$2" ;;
        --headset-mode) headset_mode="$2" ;;
      esac
      shift 2 ;;
    --joint-range-deg|--tcp-speed-mm-s|--tcp-accel-mm-s2|--joint-speed-deg-s|--joint-accel-deg-s2|--controller-speed-percent|--translation-gain|--input-timeout-ms|--orientation-range-deg|--clutch|--gripper-max-width-mm|--gripper-open-mm|--gripper-closed-mm|--gripper-speed-mm-s|--gripper-accel-mm-s2|--gripper-force-n)
      [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
      extra_args+=("$1" "$2"); shift 2 ;;
    --execute) execute=true; shift ;;
    --preview) execute=false; shift ;;
    --print-config) print_config=true; shift ;;
    --keep-quest-awake|--gripper|--no-gripper|--enable-on-start) extra_args+=("$1"); shift ;;
    --help|-h)
      echo "Quest wrapper defaults: preview, can1/left hand, workspace100mm, duration120s, headset-mode desktop."
      echo "can1=viewer-left X/Y; can0=viewer-right A/B. Hold A/X to follow, release to HOLD; --gripper enables index-trigger width following."
      echo "--print-config only validates/prints parameters; no CAN/ADB/device changes."
      exec "$root/scripts/start_safe_teleop.sh" --help ;;
    *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
  esac
done
case "$channel" in
  can0) hand=right ;;
  can1) hand=left ;;
  *) echo "channel must be can0 or can1" >&2; exit 2 ;;
esac
args=(--channel "$channel" --hand "$hand" --duration "$duration" --workspace-mm "$workspace_mm" --headset-mode "$headset_mode" "${extra_args[@]}")
if $execute; then
  proof="$(python3 - "$root/config/held_sessions.json" "$channel" <<'PY'
import json,sys
print(json.load(open(sys.argv[1]))[sys.argv[2]])
PY
)"
  [[ -f "$proof/manifest.json" ]] || { echo "Recorded HOLD proof missing" >&2; exit 2; }
  args+=(--execute --resume-hold "$proof")
fi
if $print_config; then
  args+=(--print-config)
elif $execute; then
  echo "Real protected single-arm control: $channel / $hand. Keep hands outside the robot workspace."
else
  echo "Target preview: $channel / $hand. No arm or gripper control frames."
fi
exec "$root/scripts/start_safe_teleop.sh" "${args[@]}"
