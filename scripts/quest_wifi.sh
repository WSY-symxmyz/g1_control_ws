#!/usr/bin/env bash
# Temporary classic ADB over a trusted private network. Keep USB attached during setup.
set -euo pipefail
cd "$(dirname "$0")/.."
adb=${G1_ADB:-"$PWD/log/phase9/platform-tools/adb"}
[[ -x "$adb" ]] || adb=$(command -v adb)
case "${1:-}" in
  start)
    [[ $("$adb" -d shell getprop ro.product.model) == *Quest* ]]
    serial=$("$adb" -d shell getprop ro.serialno)
    [[ -n "$serial" ]]
    ip=$("$adb" -d shell ip -4 -o addr show wlan0 | awk '{split($4,a,"/");print a[1];exit}')
    [[ "$ip" =~ ^(192\.168\.|10\.|172\.(1[6-9]|2[0-9]|3[01])\.) ]] || exit 1
    ip route get "$ip" | grep -q ' dev wl'
    endpoint="$ip:5555"
    echo "Starting temporary ADB at $endpoint. Keep USB connected until verified."
    "$adb" -d tcpip 5555
    for attempt in 1 2 3; do
      sleep 2
      timeout 6 "$adb" connect "$endpoint" || continue
      echo "If requested, accept the Quest debugging prompt."
      timeout 45 "$adb" -s "$endpoint" wait-for-device || continue
      if [[ $(timeout 5 "$adb" -s "$endpoint" shell getprop ro.serialno) == "$serial" ]]; then
        echo "Verified Quest. Stop with $0 stop $endpoint"
        exit 0
      fi
    done
    "$adb" disconnect "$endpoint" || true
    "$adb" -d usb || { echo "Restore USB debugging manually after authorization: adb -d usb" >&2; exit 1; }
    exit 1 ;;
  stop)
    endpoint=${2:?Supply Quest IP:5555}
    [[ "$endpoint" =~ ^[0-9.]+:5555$ ]]
    [[ $("$adb" -s "$endpoint" shell getprop ro.product.model) == *Quest* ]]
    "$adb" -s "$endpoint" usb
    "$adb" disconnect "$endpoint" || true ;;
  *) echo "Usage: $0 start | stop IP:5555" >&2; exit 2 ;;
esac
