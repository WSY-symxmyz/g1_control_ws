"""HARDWARE. Quest UDP teleoperation of the arms. Use scripts/quest_robot.sh only."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml
from g1_changer_description import COMMAND_NAMES, CONFIGS


def controller_limits(margin=.02):
    """Joint limits of the arm controller, slightly inside, so targets can be reached."""
    path = Path(get_package_share_directory("g1_control_interface")) / "config" / "joint_limits.yaml"
    params = next(iter(yaml.safe_load(path.read_text()).values()))["ros__parameters"]
    index = [params["joint_limit_names"].index(name) for name in COMMAND_NAMES]
    return [[params[f"joint_limit_{end}_positions"][i] + sign * margin for i in index]
            for end, sign in (("min", 1), ("max", -1))]


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("confirmed") != "yes":
        raise ValueError("Start hardware teleoperation with scripts/quest_robot.sh")
    lower, upper = controller_limits()
    params = dict(
        ik_joint_lower=lower, ik_joint_upper=upper,
        simulation=False, allow_hardware_quest=True, xr_backend="udp", arm_tracking_mode="absolute",
        urdf_model=value("urdf_model"), arm_model="G1ARM5", enable_xr=True, enable_ik=True,
        enable_arm=True, enable_loco=False, enable_gripper=value("enable_gripper") == "true",
        gravity_compensation=True, gravity_reference="actual",
        gravity_scale=float(value("gravity_scale")), workspace_limit=True, workspace_box=value("workspace_box"), ik_reference="command", stall_guard=True,
        clearance_limit_m=float(value("clearance_mm")) / 1000, ik_min_abduction_rad=float(value("min_abduction")),
        headset_wear=value("headset_wear"), ik_restart_after=30, require_deadman=True,
        control_rate_hz=60., ik_filter_weights=[1.], ik_regularization_weight=.001,
        ik_smooth_weight=.01, ik_rotation_weight=.1, ik_max_output_step_rad=.1,
        takeover_max_distance_m=.8, takeover_speed_mps=.12, takeover_turn_rps=.5,
        takeover_min_sec=1., takeover_joint_rps=.35, udp_port=int(value("udp_port")))
    config = PathJoinSubstitution([FindPackageShare("g1_xr_teleop"), "config", "xr_teleop.yaml"])
    return [Node(package="g1_xr_teleop", executable="xr_teleop_node", output="screen",
                 parameters=[config, params], on_exit=Shutdown(reason="XR closed"))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("confirmed", default_value="no"),
        DeclareLaunchArgument("urdf_model", default_value="left", choices=list(CONFIGS)),
        DeclareLaunchArgument("enable_gripper", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("workspace_box", default_value="none", choices=["none", "first", "wide"]),
        DeclareLaunchArgument("clearance_mm", default_value="5"),
        DeclareLaunchArgument("min_abduction", default_value="0.06"),
        DeclareLaunchArgument("headset_wear", default_value="head", choices=["head", "neck"]),
        DeclareLaunchArgument("gravity_scale", default_value="1.0"),
        DeclareLaunchArgument("udp_port", default_value="47110"),
        OpaqueFunction(function=nodes)])
