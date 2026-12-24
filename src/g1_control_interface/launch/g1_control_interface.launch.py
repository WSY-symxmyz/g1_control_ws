from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


# 80 % of the sliding friction fitted on this robot on 2026-12-25, in Nm.
SMOOTH = {
    "arm_friction_joints": ["left_shoulder_pitch", "left_shoulder_roll", "left_elbow_pitch",
                            "right_shoulder_pitch", "right_shoulder_roll", "right_elbow_pitch"],
    "arm_friction_nm": [0.50, 0.24, 0.42, 0.28, 0.22, 0.32],
    "arm_friction_kd": 3.0,
}


def generate_launch_description():
    share_dir = get_package_share_directory("g1_control_interface")
    config_path = os.path.join(share_dir, "config", "controller.yaml")
    limits_path = os.path.join(share_dir, "config", "joint_limits.yaml")
    arm_model = LaunchConfiguration("arm_model")
    arm_model_config = PythonExpression(
        [
            '"',
            share_dir,
            '/config/" + ("g1_arm7.yaml" if "',
            arm_model,
            '" == "G1ARM7" else "g1_arm5.yaml")',
        ]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_speed_rps", default_value="0.0",
                description="Joint speed limit, at most 1.5. 0 keeps the YAML value (0.5 rad/s)",
            ),
            DeclareLaunchArgument(
                "arm_velocity_feedforward", default_value="false", choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "arm_smooth", default_value="false", choices=["true", "false"],
                description="Compensate joint friction and raise the damping of the main arm joints",
            ),
            DeclareLaunchArgument(
                "enable_loco", default_value="true", choices=["true", "false"],
                description="False sends no sport API requests and never changes the FSM",
            ),
            DeclareLaunchArgument(
                "arm_model",
                default_value="G1ARM5",
                description="Upper-body joint layout: G1ARM5 or G1ARM7",
            ),
            OpaqueFunction(function=lambda context: [Node(
                package="g1_control_interface",
                executable="g1_controller_main",
                name="g1_controller_node",
                output="screen",
                parameters=[
                    config_path,
                    limits_path,
                    arm_model_config,
                    {"arm_model": arm_model,
                     "arm_speed_rps": ParameterValue(LaunchConfiguration("arm_speed_rps"), value_type=float),
                     "arm_velocity_feedforward": ParameterValue(
                         LaunchConfiguration("arm_velocity_feedforward"), value_type=bool),
                     "enable_loco": ParameterValue(LaunchConfiguration("enable_loco"), value_type=bool)},
                    *([SMOOTH] if LaunchConfiguration("arm_smooth").perform(context) == "true" else []),
                ],
            )])
        ]
    )
