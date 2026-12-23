#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
adb=${G1_ADB:-"$PWD/log/phase9/platform-tools/adb"}
[[ -x "$adb" ]] || adb=$(command -v adb)
apk=log/phase10/G1QuestReader.apk
bt=log/phase10/build-tools_r34-linux/android-14
pkg=com.asanolab.g1.questreader
"$bt/apksigner" verify "$apk"
info=$("$bt/aapt" dump badging "$apk")
[[ "$info" == "package: name='$pkg'"* ]] || exit 1
serial=$("$adb" -d get-serialno)
[[ $("$adb" -s "$serial" shell getprop ro.product.model) == *Quest* ]] || exit 1
"$adb" -s "$serial" install --no-incremental -r "$apk"
"$adb" -s "$serial" shell pm path "$pkg"
