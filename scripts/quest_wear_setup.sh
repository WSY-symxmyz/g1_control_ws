#!/usr/bin/env bash
# Measure how the headset hangs on the neck. Input only, no robot and no ROS nodes.
# Needed once before --wear neck. Repeat it after changing the strap a lot.
cd "$(dirname "$0")/.." || exit 1
source "$HOME/.venvs/g1_xr_teleop/bin/activate"
source ../setup.sh >/dev/null
source install/setup.bash
if pgrep -f "xr_teleop_node" >/dev/null; then
    echo "STOP: close the running teleoperation first" >&2; exit 1
fi
echo "Open G1 Quest Reader in the headset."
exec python3 -W ignore -m g1_xr_teleop.wear_setup "$@"
