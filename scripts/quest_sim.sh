#!/usr/bin/env bash
# Fixed simulation-only entry point. No transport to the robot.
# quest_sim.sh [udp|webxr|native|passthrough] [usb|wifi] [IP:port]
#              [--mode relative|absolute] [--model NAME] [--frame auto|world|head] [--wear head|neck] [--no-viewer]
set -e
cd "$(dirname "$0")/.."
usage() { sed -n '3,4s/^# //p' "$0" >&2; exit 2; }
mode=auto model=both frame=auto viewer=true wear=
args=()
while (($#)); do
    case "$1" in
        --mode) mode=${2:?}; shift ;;
        --model) model=${2:?}; shift ;;
        --frame) frame=${2:?}; shift ;;
        --wear) wear=${2:?}; shift ;;
        --no-viewer) viewer=false ;;
        -*) usage ;;
        *) args+=("$1") ;;
    esac
    shift
done
backend=${args[0]:-udp}
transport=${args[1]:-usb}
serial=${args[2]:-}
case "$backend" in webxr|native|passthrough|udp) ;; *) usage ;; esac
# The neck is the usual position. The other inputs measure hands from the head.
[[ -n $wear ]] || { [[ $backend == udp && $frame != head ]] && wear=neck || wear=head; }
[[ $wear == head || $wear == neck ]] || usage
if [[ $wear == neck && ! -f ${XDG_CONFIG_HOME:-$HOME/.config}/g1_quest/wear_neck.json ]]; then
    echo "STOP: run scripts/quest_wear_setup.sh once, or use --wear head" >&2; exit 1
fi
source "$HOME/.venvs/g1_xr_teleop/bin/activate"
source ../setup.sh
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
./scripts/sim_dds_clean.sh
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
[[ $backend != udp ]] || transport=direct
printf '%s %s %s %s %s\n' "$backend" "$transport" "$mode" "$model" "$frame" > "$run/input.txt"
[[ $backend != webxr ]] || ip -o -4 addr show up | awk '$2 ~ /^wl/ {split($4,a,"/"); print "Quest: https://"a[1]":8012/?ws=wss://"a[1]":8012"}'
[[ $backend != udp ]] || { transport=usb; echo "Open G1 Quest Reader in the headset. It connects by itself."; }
trap 'echo "Stopping simulation..."' INT
rc=0
ros2 launch g1_xr_teleop g1_xr_teleop.launch.py simulation:=true urdf_model:="$model" \
    xr_backend:="$backend" xr_transport:="$transport" pose_frame:="$frame" headset_wear:="$wear" \
    ${serial:+quest_serial:="$serial"} \
    arm_tracking_mode:="$mode" enable_xr:=true enable_ik:=true enable_arm:=true \
    enable_gripper:=true enable_loco:=false sim_tracking:=velocity sim_viewer:="$viewer" || rc=$?
trap - INT
if [[ -s "$G1_SIM_SESSION" ]]; then
    python3 scripts/quest_report.py "$G1_SIM_SESSION"
    if [[ $backend != webxr ]]; then python3 scripts/quest_input_report.py "$G1_SIM_SESSION"; fi
    if [[ -s "$run/packets.csv" ]]; then python3 scripts/quest_timing.py "$run/packets.csv"; fi
    if [[ -s "$run/samples.csv" ]]; then
        /usr/bin/python3 -I scripts/quest_plot.py "$run/samples.csv" || echo "Plot unavailable. CSV saved."
    fi
fi
exit "$rc"
