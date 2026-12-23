# G1 Quest Reader

G1 Quest Reader is a Quest 3 controller source for local MuJoCo experiments.
It submits only the OpenXR FB passthrough reconstruction layer. There is no
virtual scene, UI, screen sharing or camera capture permission.
Version 2.0 adds authenticated UDP to one paired PC. See the
[workspace guide](../../README.md#quest-3-direct-udp-simulation-only).
The Quest compositor shows the actual surroundings, including the PC display.
Physical visibility depends on headset settings, exposure and room lighting.

## Build and install

On Linux x86-64 use JDK 11, CMake 3.22+, Make, curl, zip, unzip and adb.
From the workspace root, after reviewing the Android and Meta SDK terms, run

```bash
./scripts/quest_android_deps.sh
./scripts/quest_apk_build.sh
./scripts/quest_passthrough_install.sh
```

The dependency script pins downloads by SHA-256. The build uses the NDK
toolchain, CMake, javac, D8, aapt, zipalign and apksigner directly. The
local debug key and APK are under `log/phase10/`. Preserve `local-debug.jks`
if you need in-place upgrades. This key uses the public debug password and
is unsuitable for distribution. Do not commit it. A different key cannot
update an installed copy. The installer targets only the USB Quest and the
package `com.asanolab.g1.questreader`. The original Oculus Reader is untouched.

## Usage

```bash
source ~/.venvs/g1_xr_teleop/bin/activate
source ../setup.sh
export G1_ADB="$PWD/log/phase9/platform-tools/adb"
ros2 run g1_xr_teleop quest_probe --reader passthrough --seconds 15
./scripts/quest_sim.sh passthrough usb
```

If using system platform-tools, set G1_ADB to the absolute adb path instead.
If already running, resume G1 Quest Reader in the headset. A pure view of the
room can look like Home. Confirm increasing event counts. Close the system
menu, wake both controllers and release both grips for two seconds. Use the
side grip to engage each arm, the index trigger for the gripper and right A
to stop. Keep the head steady. The original head-relative format includes
head pitch and roll. After loss of focus or tracking, release both grips to
re-arm. Ctrl+C ends recording. To close the headset app separately run

```bash
"$G1_ADB" -d shell am force-stop com.asanolab.g1.questreader
```

The app writes controller data to the Android log under G1QuestPose.
G1QuestReader logs session state and layer initialization. Restrict debugging
access to trusted hosts. A missing controller pair or loss of focus emits an
invalid marker after a valid frame. The PC also gates stale input. No robot
control path is enabled for this backend.

## Direct link

`app/src/g1_link.hpp` defines the packets and is mirrored by `quest_link.py`.
Poses are OpenXR grip and view poses in STAGE space (LOCAL if unavailable) at the
predicted display time. `quest_pair.sh` writes `link.conf` with the key into the
app's external files folder. Without it UDP stays off and logcat still works.
`--no-wifi-lock` disables the low-latency Wi-Fi request for comparison tests.
`test_sender.cpp` runs the same link code on Linux. Monocypher 4.0.2 is included
under its own licence in `third_party/monocypher`.

## Sources

The wire format follows jborbik/oculus_reader revision 9689484. The native
entry point replaces the sample UI and uses Meta SampleXrFramework v85's
default Touch bindings, grip poses and button states. It sends the fields
used by g1_xr_teleop, omitting unused touch flags. Raw data uses a separate
log tag from the original. The included LICENSE is from the Oculus Reader
repository. SDK dependencies retain their own licenses and notices.

- [Oculus Reader](https://github.com/jborbik/oculus_reader/tree/9689484d319c4798e54d59509b192436647b7427)
- [Meta OpenXR SDK](https://github.com/meta-quest/Meta-OpenXR-SDK/tree/v85)
- [Khronos OpenXR SDK](https://github.com/KhronosGroup/OpenXR-SDK)

## Ubuntu USB access

If adb says `no permissions`, use `lsusb -d 2833:` to identify the Quest.
Check that the bus and device numbers refer to the connected Quest before
granting temporary access. Substitute the current three-digit numbers for
BUS and DEV. This grant expires when USB re-enumerates. Restarting adb
interrupts other adb jobs on the same computer.

```bash
sudo setfacl -m "u:$USER:rw" /dev/bus/usb/BUS/DEV
"$G1_ADB" kill-server
"$G1_ADB" devices -l
```
