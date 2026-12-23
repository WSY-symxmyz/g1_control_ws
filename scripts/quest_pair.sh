#!/usr/bin/env bash
# Pair this PC with G1 Quest Reader over authorized USB debugging. Never prints the key.
# Usage: quest_pair.sh [--peer PC_WIFI_IP] [--no-wifi-lock] [--rotate]
set -euo pipefail
cd "$(dirname "$0")/.."
adb=${G1_ADB:-"$PWD/log/phase9/platform-tools/adb"}
[[ -x "$adb" ]] || adb=$(command -v adb)
pkg=com.asanolab.g1.questreader
key=$HOME/.config/g1_quest/pair.key
extra=""
rotate=0
while (($#)); do
  case "$1" in
    --peer) [[ ${2:-} =~ ^[0-9]+(\.[0-9]+){3}$ ]] || { echo "Supply an IPv4 address" >&2; exit 2; }
            extra+="peer=$2"$'\n'; shift ;;
    --no-wifi-lock) extra+="wifi_low_latency=0"$'\n' ;;
    --rotate) rotate=1 ;;
    *) echo "Usage: $0 [--peer PC_WIFI_IP] [--no-wifi-lock] [--rotate]" >&2; exit 2 ;;
  esac
  shift
done
[[ $("$adb" -d shell getprop ro.product.model) == *Quest* ]] || { echo "Connect an authorized Quest by USB" >&2; exit 1; }
"$adb" -d shell pm path "$pkg" >/dev/null || { echo "Install the app first" >&2; exit 1; }
umask 077
mkdir -p "$(dirname "$key")"
if [[ ! -f "$key" || $rotate == 1 ]]; then
  python3 -c 'import secrets; print(secrets.token_hex(32))' > "$key.new"
  mv "$key.new" "$key"
fi
dir=/sdcard/Android/data/$pkg/files
"$adb" -d shell "[ -d $dir ]" || { echo "Open G1 Quest Reader once in the headset, then retry" >&2; exit 1; }
tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
{ printf 'key=%s\n' "$(cat "$key")"; printf '%s' "$extra"; } > "$tmp"
"$adb" -d push "$tmp" "$dir/link.conf" >/dev/null
"$adb" -d shell am force-stop "$pkg"
echo "Paired. Open G1 Quest Reader in the headset. USB can be unplugged."
