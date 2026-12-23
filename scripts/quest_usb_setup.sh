#!/usr/bin/env bash
# Install the pinned upstream APK only on a single, authorized USB Quest.
set -eu
cd "$(dirname "$0")/.."
mkdir -p log/phase9
cd log/phase9
commit=9689484d319c4798e54d59509b192436647b7427
digest=6ddd90d8bced3a9533ae36099c950238fdb3ffd5feb5a6daa0afd63ac484cdb0
adb=${G1_ADB:-"$PWD/platform-tools/adb"}
if [[ ! -x $adb ]]; then
    adb=$(command -v adb) || { echo "Install Android SDK Platform Tools and set G1_ADB." >&2; exit 1; }
fi
if [[ ! -f reader.apk ]]; then
    curl -fsSL "https://media.githubusercontent.com/media/jborbik/oculus_reader/$commit/oculus_reader/APK/teleop-debug.apk" -o reader.apk.part
    echo "$digest  reader.apk.part" | sha256sum -c -
    mv reader.apk.part reader.apk
fi
echo "$digest  reader.apk" | sha256sum -c -
serial=$("$adb" -d get-serialno)
model=$("$adb" -s "$serial" shell getprop ro.product.model)
[[ "$model" == *Quest* ]] || { echo "Expected USB Quest. Stopping." >&2; exit 1; }
installed=$("$adb" -s "$serial" shell pm list packages com.rail.oculus.teleop)
if [[ $installed == *package:com.rail.oculus.teleop* ]]; then
    echo "Oculus Reader already installed. Existing package left intact."
else
    "$adb" -s "$serial" install -t reader.apk
fi
"$adb" -s "$serial" shell pm path com.rail.oculus.teleop
