#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
#1:1 ideal translation; actual motion remains bounded by all explicit caps.
exec "$root/scripts/start_quest_control.sh" --channel can1 --workspace-mm 300 \
  --enable-on-start --clutch button --orientation-range-deg 0 --translation-gain 1 --tcp-speed-mm-s 50 --tcp-accel-mm-s2 100 \
  --joint-speed-deg-s 10 --joint-accel-deg-s2 30 --controller-speed-percent 10 \
  --gripper --gripper-max-width-mm 100 --gripper-open-mm 100 --gripper-speed-mm-s 5 --gripper-accel-mm-s2 20 --gripper-force-n 1 "$@"
