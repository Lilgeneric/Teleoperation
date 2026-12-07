#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ${EUID} -ne 0 ]]; then
  echo "需要管理员权限：sudo bash $0" >&2
  exit 2
fi
install -m 0644 "$root/config/70-quest-teleoperation.rules" /etc/udev/rules.d/70-quest-teleoperation.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb --attr-match=idVendor=2833 --action=add
udevadm settle --timeout=10
echo "Quest USB 权限已配置。请在头显里允许本机 USB 调试；不涉及机械臂。"
