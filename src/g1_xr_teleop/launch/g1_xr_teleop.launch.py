from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from g1_changer_description import CONFIGS


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    sim = value("simulation") == "true"
    if not sim and value("xr_backend") != "webxr":
        raise ValueError("Native Quest currently supports simulation only")
    gravity = value("gravity_compensation")
    shared = dict(urdf_model=value("urdf_model"),
                  gravity_reference=value("gravity_reference"),
                  gravity_scale=float(value("gravity_scale")),
                  gravity_compensation=sim if gravity == "auto" else gravity == "true")
    xr = dict(shared, simulation=sim, headset_wear=value("headset_wear"), xr_backend=value("xr_backend"),
              xr_transport=value("xr_transport"),
              quest_serial=ParameterValue(value("quest_serial"), value_type=str), arm_model=value("arm_model"),
              ik_backend=value("ik_backend"), pose_frame=value("pose_frame"),
              udp_port=int(value("udp_port")),
              ik_rotation_weight=float(value("ik_rotation_weight")), arm_tracking_mode=value("arm_tracking_mode"))
    for key in ("enable_xr", "enable_ik", "enable_gripper", "enable_arm", "enable_loco", "print_debug"):
        xr[key] = value(key) == "true"
    actions = []
    if sim and value("collision_guard") == "true":
        xr.update(clearance_limit_m=.005, clearance_brake_sec=.12, ik_min_abduction_rad=.06, ik_restart_after=30,
                  ik_reference="command")
    if sim:
        xr.update(enable_loco=False, control_rate_hz=60., ik_max_output_step_rad=.16)
        if value("sim_tracking") != "baseline":
            xr.update(ik_filter_weights=[1.0], ik_regularization_weight=.001, ik_smooth_weight=.01)
        params = dict(shared, sim_viewer=value("sim_viewer") == "true",
                      sim_tracking=value("sim_tracking"),
                      sim_joint_speed=float(value("sim_joint_speed")))
        actions.append(Node(package="g1_mujoco_sim", executable="arm_sim", output="screen",
                            parameters=[params], on_exit=Shutdown(reason="Simulator closed")))
    actions.append(Node(package="g1_xr_teleop", executable="xr_teleop_node", output="screen",
                        parameters=[value("config_file"), xr], on_exit=Shutdown(reason="XR closed")))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument("headset_wear", default_value="head", choices=["head", "neck"]),
        DeclareLaunchArgument("xr_backend", default_value="webxr", choices=["webxr", "native", "passthrough", "udp"]),
        DeclareLaunchArgument("pose_frame", default_value="auto", choices=["auto", "world", "head"]),
        DeclareLaunchArgument("udp_port", default_value="47110"),
        DeclareLaunchArgument("collision_guard", default_value="true", choices=["true", "false"],
                              description="Simulation only: keep the arms off the body and each other"),
        DeclareLaunchArgument("ik_rotation_weight", default_value="0.0",
                              description="0: 0.1 in simulation, the model value on hardware"),
        DeclareLaunchArgument("xr_transport", default_value="usb", choices=["usb", "wifi"]),
        DeclareLaunchArgument("quest_serial", default_value=""),
        DeclareLaunchArgument("config_file", default_value=PathJoinSubstitution(
            [FindPackageShare("g1_xr_teleop"), "config", "xr_teleop.yaml"])),
        DeclareLaunchArgument("dry_run", default_value="removed", choices=["removed"],
                              description="Removed. Use simulation:=true for MuJoCo."),
        DeclareLaunchArgument("urdf_model", default_value="both", choices=list(CONFIGS)),
        DeclareLaunchArgument("gravity_compensation", default_value="auto", choices=["auto", "true", "false"]),
        DeclareLaunchArgument("gravity_reference", default_value="actual", choices=["actual", "target"]),
        DeclareLaunchArgument("gravity_scale", default_value="1.0"),
        DeclareLaunchArgument("sim_tracking", default_value="velocity",
                              choices=["baseline", "interpolated", "velocity"]),
        DeclareLaunchArgument("sim_joint_speed", default_value="4.0"),
        DeclareLaunchArgument("arm_model", default_value="G1ARM5", choices=["G1ARM5", "G1ARM7"]),
        DeclareLaunchArgument("arm_tracking_mode", default_value="auto", choices=["auto", "relative", "absolute"]),
        DeclareLaunchArgument("ik_backend", default_value="native_optimization",
                              choices=["native_optimization", "unitree_casadi"]),
    ]
    for key in ("simulation", "sim_viewer", "enable_xr", "enable_ik", "enable_arm",
                "enable_gripper", "enable_loco", "print_debug"):
        default = key in ("simulation", "sim_viewer", "enable_arm", "enable_loco")
        args.append(DeclareLaunchArgument(key, default_value=str(default).lower(), choices=["true", "false"]))
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
