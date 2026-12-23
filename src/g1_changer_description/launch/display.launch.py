from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "g1_changer_description"


def start(context, share):
    config = LaunchConfiguration("config").perform(context)
    opening = float(LaunchConfiguration("opening").perform(context))
    if not 0 <= opening <= 1:
        raise ValueError("opening must be in [0,1]")
    description = (share / "urdf" / (config + ".urdf")).read_text()
    options = dict(namespace="g1_preview", output="screen",
                   remappings=[("/tf", "tf"), ("/tf_static", "tf_static"),
                               ("/joint_states", "joint_states")])
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], **options),
        Node(package=PACKAGE, executable="preview_states",
             parameters=[{"config": config, "opening": opening}], **options),
    ]
    if LaunchConfiguration("rviz").perform(context) == "true":
        nodes.append(Node(package="rviz2", executable="rviz2",
                          arguments=["-d", str(share / "config" / "display.rviz")], **options))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE))
    configs = sorted(path.stem for path in (share / "urdf").glob("*.urdf"))
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="both", choices=configs),
        DeclareLaunchArgument("opening", default_value="0.5"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=start, args=[share]),
    ])
