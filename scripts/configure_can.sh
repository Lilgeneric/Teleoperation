#!/usr/bin/env bash
set -euo pipefail
# Configure transport only. Never send CAN application frames.
restart=false
if [[ ${1:-} == --restart ]]; then restart=true; shift; fi
if [[ ${EUID} -ne 0 ]]; then
  echo "需要管理员权限：sudo bash $0 [--restart] can0 can1" >&2
  exit 2
fi
if [[ $# -eq 0 ]]; then set -- can0 can1; fi
for iface in "$@"; do
  [[ "$iface" =~ ^[a-zA-Z0-9_.:-]{1,15}$ ]] || { echo "接口名无效" >&2; exit 2; }
  [[ -r "/sys/class/net/$iface/type" ]] || { echo "$iface 不存在" >&2; exit 2; }
  [[ $(cat "/sys/class/net/$iface/type") == 280 ]] || { echo "$iface 不是 CAN 接口" >&2; exit 2; }
done
for iface in "$@"; do
  if "$restart"; then
    echo "$iface：重启 CAN 传输接口（不发送应用帧）"
    ip link set dev "$iface" down
  fi
  if ip -o link show dev "$iface" | grep -q '<[^>]*\bUP\b'; then
    if ip -details link show dev "$iface" | grep -q 'bitrate 1000000 '; then
      echo "$iface 已启用且速率为 1 Mbps，保持现状"
      continue
    fi
    echo "$iface 已启用但速率不同；本脚本不会中断正在使用的接口" >&2
    exit 3
  fi
  ip link set dev "$iface" type can bitrate 1000000
  ip link set dev "$iface" up
  ip -details -statistics link show dev "$iface"
done
echo "CAN 传输层配置完成；没有发送使能、运动、复位或其他 CAN 应用帧。"
