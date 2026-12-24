#!/usr/bin/env bash
# HARDWARE. Moves the real G1 arms from the Quest over UDP. Arms only, never walking.
# quest_robot.sh [--model left] [--speed slow|normal|fast] [--box none|first|wide]
#                [--wear head|neck] [--gap MM] [--no-smooth] [--gripper] [--check] [--fake]
# --check runs the read-only preflight and stops. --fake opens a MuJoCo robot instead.
cd "$(dirname "$0")/.." || exit 1
model=left gripper=false check=0 fake=0 port=47110 speed=normal box=none wear=neck gap=5 smooth=true
while (($#)); do
    case "$1" in
        --model) model=${2:?}; shift ;;
        --speed) speed=${2:?}; shift ;;
        --wear) wear=${2:?}; shift ;;
        --gap) gap=${2:?}; shift ;;
        --box) box=${2:?}; shift ;;
        --gripper) gripper=true ;;
        --smooth) smooth=true ;;
        --no-smooth) smooth=false ;;
        --check) check=1 ;;
        --fake) fake=1 ;;
        *) sed -n '3,6s/^# //p' "$0" >&2; exit 2 ;;
    esac
    shift
done
case "$speed" in
    slow) rps=0.5 ;;
    normal) rps=1.0 ;;
    fast) rps=1.5 ;;
    *) echo "Speed must be slow, normal or fast" >&2; exit 2 ;;
esac
[[ $box == none || $box == first || $box == wide ]] || { echo "Box must be none, first or wide" >&2; exit 2; }
[[ $wear == head || $wear == neck ]] || { echo "Wear must be head or neck" >&2; exit 2; }
[[ $gap =~ ^[0-9]+$ ]] && ((gap >= 5 && gap <= 50)) || { echo "Gap must be 5 to 50 mm" >&2; exit 2; }
if ((!check)) && [[ $wear == neck && ! -f ${XDG_CONFIG_HOME:-$HOME/.config}/g1_quest/wear_neck.json ]]; then
    echo "STOP: run scripts/quest_wear_setup.sh once, or use --wear head" >&2; exit 1
fi
source scripts/env.sh || exit 1
unset ROS_LOCALHOST_ONLY ROS_DOMAIN_ID
if ((fake)); then
    unset CYCLONEDDS_URI
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    ./scripts/sim_dds_clean.sh
    echo "FAKE ROBOT. Isolated domain 97. Correct load, joint friction as measured on the real robot."
fi
if ((!fake)) && [[ -z $G1_NET_IF ]]; then
    echo "STOP: no network interface has a 192.168.123.x address. Connect the robot cable and set the" >&2
    echo "PC address, or name the interface with G1_NET_IF" >&2; exit 1
fi
if pgrep -f "xr_teleop_node|g1_controller_main" >/dev/null; then
    echo "STOP: a teleoperation or controller process is already running" >&2; exit 1
fi
twin=
stop_twin() { [[ -z $twin ]] || kill -INT -- "-$twin" 2>/dev/null; }
if ((fake)) && [[ -z ${G1_FAKE_RUNNING:-} ]]; then
    view=--viewer; [[ -n ${DISPLAY:-} ]] || view=
    setsid python3 -m g1_mujoco_sim.fake_robot --model "$model" $view > /dev/null 2>&1 &
    twin=$!
    trap stop_twin EXIT
    sleep 4
fi
echo "Checking the robot (read only) ..."
python3 scripts/quest_robot_check.py "$model" "$gripper" || exit 1
((check)) && exit 0
cat <<TEXT

  $( ((fake)) && echo "SIMULATED ROBOT" || echo "REAL ROBOT" ). Model $model, gripper $gripper, absolute mode, hand box $box, headset on the $wear, $speed: up to $rps rad/s per joint, friction compensation $smooth.
  - Hold the emergency stop, or have a second person hold it.
  - Nobody within arm's reach. Nothing in front of or beside the arms.
  - Arms slow down and stop about $gap mm before the body or each other, by model only. Cables and
    surroundings are not checked.
  - Release a grip to stop that arm. Right A stops both.
  - Before Ctrl+C, lower the arms to their resting pose. The robot then takes them back.

TEXT
read -rp "Type MOVE to start: " answer
[[ $answer == MOVE ]] || { echo "Cancelled. Nothing was sent."; exit 1; }
umask 077
mkdir -p log/robot
run=$(mktemp -d "$PWD/log/robot/$(date +%Y%m%d-%H%M%S)-XXXXXX")
export G1_ROBOT_SESSION="$run/session.jsonl"
echo "Data: $run"
((fake)) && touch "$run/fake"
printf "%s %s gripper=%s box=%s wear=%s gap=%s smooth=%s\n" "$model" "$speed" "$gripper" "$box" "$wear" "$gap" "$smooth" > "$run/input.txt"
# The controller runs in its own group, so Ctrl+C reaches teleoperation first.
setsid ros2 launch g1_control_interface g1_control_interface.launch.py enable_loco:=false \
    arm_speed_rps:="$rps" arm_velocity_feedforward:=true arm_smooth:="$smooth" \
    > "$run/controller.log" 2>&1 &
controller=$!
setsid python3 scripts/quest_robot_log.py "$run/robot.csv" > "$run/recorder.log" 2>&1 &
recorder=$!
released=0
finish() {
    ((released)) && return
    released=1
    trap '' INT TERM HUP
    echo "Teleoperation ended. The robot takes its arms back in 3 s. Keep clear."
    sleep 3
    if ! timeout 10 ros2 service call /g1/arm/stop g1_control_msgs/srv/StopArm "{}" | grep -E "success=True"; then
        echo "WARNING: release was not confirmed. Be ready with the emergency stop." >&2
    fi
    sleep 3
    kill -INT -- "-$controller" "-$recorder" 2>/dev/null
    for _ in {1..40}; do
        kill -0 "$controller" 2>/dev/null || kill -0 "$recorder" 2>/dev/null || break
        sleep 0.2
    done
    kill -KILL -- "-$controller" "-$recorder" 2>/dev/null
    stop_twin
}
trap finish EXIT
trap ':' INT
sleep 2
kill -0 "$controller" 2>/dev/null || { cat "$run/controller.log"; exit 1; }
if ! kill -0 "$recorder" 2>/dev/null || [[ ! -f "$run/robot.csv" ]]; then
    echo "STOP: the recorder did not start"; cat "$run/recorder.log"; exit 1
fi
ros2 launch g1_xr_teleop quest_robot.launch.py confirmed:=yes urdf_model:="$model" enable_gripper:="$gripper" workspace_box:="$box" headset_wear:="$wear" clearance_mm:="$gap" udp_port:="$port"
finish
trap - INT
[[ -s "$G1_ROBOT_SESSION" ]] && python3 scripts/quest_report.py "$G1_ROBOT_SESSION"
[[ -s "$run/packets.csv" ]] && python3 scripts/quest_timing.py "$run/packets.csv" > /dev/null && echo "$run/packets.json"
[[ -s "$run/samples.csv" ]] && /usr/bin/python3 -I scripts/quest_plot.py "$run/samples.csv"
[[ -s "$G1_ROBOT_SESSION" && -s "$run/robot.csv" ]] && python3 scripts/quest_robot_eval.py "$run" > "$run/evaluation.txt" 2>&1
[[ -s "$run/evaluation.txt" ]] && python3 scripts/quest_error_plot.py "$run" > /dev/null 2>&1 && echo "$run/tracking_error.png"
exit 0
