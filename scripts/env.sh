# Source this file. It prepares one shell for every script in this folder.
# Optional overrides:
#   UNITREE_ROS2  folder of the unitree_ros2 checkout. Default: the parent of this workspace
#   G1_VENV       Python environment. Default: ~/.venvs/g1_xr_teleop
#   G1_NET_IF     wired interface to the robot. Default: the one with a 192.168.123.x address
_g1_ws=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
_g1_unitree=${UNITREE_ROS2:-$(dirname "$_g1_ws")}
_g1_venv=${G1_VENV:-$HOME/.venvs/g1_xr_teleop}
_g1_missing=
for _g1_file in "$_g1_venv/bin/activate" /opt/ros/humble/setup.bash \
        "$_g1_unitree/cyclonedds_ws/install/setup.bash" "$_g1_ws/install/setup.bash"; do
    if [[ -f $_g1_file ]]; then
        source "$_g1_file"
    else
        echo "Missing $_g1_file. Run scripts/install.sh first" >&2
        _g1_missing=1
    fi
done
export PYTHONNOUSERSITE=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [[ -z ${G1_NET_IF:-} ]]; then
    G1_NET_IF=$(ip -o -4 addr show 2>/dev/null | awk '$4 ~ /^192\.168\.123\./ {print $2; exit}')
fi
export G1_NET_IF
if [[ -n $G1_NET_IF ]]; then
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$G1_NET_IF\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
else
    unset CYCLONEDDS_URI
fi
[[ -z $_g1_missing ]]
