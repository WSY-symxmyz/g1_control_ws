#!/usr/bin/env bash
# Install dependencies and build. Ubuntu 22.04 with ROS 2 Humble. Safe to repeat.
# install.sh [--no-apt] [--webxr]
#   --no-apt  skip system packages (no sudo)
#   --webxr   also install the browser input
set -eo pipefail
cd "$(dirname "$0")/.."
ws=$PWD
unitree=${UNITREE_ROS2:-$(dirname "$ws")}
venv=${G1_VENV:-$HOME/.venvs/g1_xr_teleop}
apt=1 webxr=0
while (($#)); do
    case "$1" in
        --no-apt) apt=0 ;;
        --webxr) webxr=1 ;;
        *) sed -n '3,5s/^# *//p' "$0" >&2; exit 2 ;;
    esac
    shift
done
say() { printf '\n== %s\n' "$*"; }
[[ -f /opt/ros/humble/setup.bash ]] || {
    echo "Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation.html" >&2; exit 1; }
[[ -d $unitree/cyclonedds_ws/src/unitree ]] || {
    echo "No Unitree messages in $unitree/cyclonedds_ws. Clone this repository inside unitree_ros2," >&2
    echo "or set UNITREE_ROS2 to that checkout. See README.md" >&2; exit 1; }
if ((apt)); then
    say "System packages (sudo)"
    sudo apt-get update
    sudo apt-get install -y build-essential cmake git curl zip unzip adb psmisc \
        python3-venv python3-colcon-common-extensions python3-matplotlib python3-yaml \
        fonts-noto-cjk libyaml-cpp-dev libgl1 libglfw3 \
        ros-humble-rmw-cyclonedds-cpp ros-humble-rmw-fastrtps-cpp ros-humble-rosidl-generator-dds-idl
fi
# Paths from other workspaces would leak into the build.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
if [[ ! -f $unitree/cyclonedds_ws/install/setup.bash ]]; then
    say "Unitree messages"
    (cd "$unitree/cyclonedds_ws" && colcon build --packages-up-to unitree_go unitree_hg unitree_api)
fi
source "$unitree/cyclonedds_ws/install/setup.bash"
say "Python environment $venv"
[[ -f $venv/bin/activate ]] || python3 -m venv --system-site-packages "$venv"
source "$venv/bin/activate"
export PYTHONNOUSERSITE=1
python3 -m pip install -q --upgrade pip "setuptools<80"
python3 -m pip install -q -r requirements.txt
((webxr == 0)) || python3 -m pip install -q -r requirements-webxr.txt
say "Build"
# The scripts must run with the interpreter of this environment.
python3 "$(command -v colcon)" build
source install/setup.bash
say "Check"
python3 -W ignore - <<'PY'
import mujoco, nacl, numpy, pinocchio, rclpy, scipy
from g1_changer_description import CONFIGS
from g1_control_msgs.msg import ArmCommandDebug
from g1_xr_teleop.clearance import Clearance
import numpy as np
for name in CONFIGS:
    assert min(Clearance(name)(np.r_[0, .15, 0, 0, 0, 0, -.15, 0, 0, 0])[0]) > 0
print("Imports and all six robot models are fine")
PY
echo
echo "Installed. Next: ./scripts/quest_robot.sh --fake --check   (no headset or robot needed)"
