#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$root/.state/android"
export ANDROID_USER_HOME="$root/.state/android"
export ANDROID_SDK_HOME="$root/.state"
export ADB_VENDOR_KEYS="$root/.state/android/adbkey"
export LD_LIBRARY_PATH="$root/.tools/usr/lib/x86_64-linux-gnu/android${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ ! -f "$ADB_VENDOR_KEYS" ]]; then
  "$root/.tools/usr/bin/adb" keygen "$ADB_VENDOR_KEYS"
fi
exec "$root/.tools/usr/bin/adb" "$@"
