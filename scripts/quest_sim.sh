#!/usr/bin/env bash
# Fixed simulation-only entry point. No transport to the robot.
set -e
cd "$(dirname "$0")/.."
source "$HOME/.venvs/g1_xr_teleop/bin/activate"
source ../setup.sh
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
backend=${1:-webxr}
transport=${2:-usb}
serial=${3:-}
if [[ $backend == native || $backend == passthrough ]]; then
    export G1_ADB="${G1_ADB:-$PWD/log/phase9/platform-tools/adb}"
    if [[ ! -x "$G1_ADB" ]]; then export G1_ADB="$(command -v adb)"; fi
    if [[ $transport == wifi && $serial != *:* ]]; then
        echo "Supply connected Quest IP:port as the third argument" >&2
        exit 2
    fi
fi
umask 077
mkdir -p log/quest
run=$(mktemp -d "$PWD/log/quest/$(date +%Y%m%d-%H%M%S)-XXXXXX")
export G1_SIM_SESSION="$run/session.jsonl"
echo "Data: $run"
printf '%s %s\n' "$backend" "$transport" > "$run/input.txt"
[[ $backend != webxr ]] || ip -o -4 addr show up | awk '$2 ~ /^wl/ {split($4,a,"/"); print "Quest: https://"a[1]":8012/?ws=wss://"a[1]":8012"}'
trap 'echo "Stopping simulation..."' INT
rc=0
ros2 launch g1_xr_teleop g1_xr_teleop.launch.py simulation:=true urdf_model:=both \
    xr_backend:="$backend" xr_transport:="$transport" \
    ${serial:+quest_serial:="$serial"} \
    arm_tracking_mode:=relative enable_xr:=true enable_ik:=true enable_arm:=true \
    enable_gripper:=true enable_loco:=false sim_tracking:=velocity sim_viewer:=true || rc=$?
trap - INT
if [[ -s "$G1_SIM_SESSION" ]]; then
    python3 scripts/quest_report.py "$G1_SIM_SESSION"
    if [[ $backend != webxr ]]; then python3 scripts/quest_input_report.py "$G1_SIM_SESSION"; fi
    if [[ -s "$run/samples.csv" ]]; then
        /usr/bin/python3 -I scripts/quest_plot.py "$run/samples.csv" || echo "Plot unavailable. CSV saved."
    fi
fi
exit "$rc"
