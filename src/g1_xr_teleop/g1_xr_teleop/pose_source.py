"""Choose the pose frame and build tracking-space inputs for the teleop node."""
import os

import numpy as np

from .wear_profile import load_wear


def resolve_tracking_mode(mode, backend):
    """auto is absolute wherever a frozen operator frame is the normal input."""
    if mode == "auto":
        return "absolute" if backend == "udp" else "relative"
    return mode


def resolve_pose_frame(frame, backend, mode):
    """world: independent poses in a frozen frame. head: original coupled mapping."""
    if frame not in ("auto", "world", "head"):
        raise ValueError("pose_frame must be auto, world or head")
    if backend == "native":
        if frame == "world":
            raise ValueError("The original APK has no independent head pose")
        return "head"
    if frame != "auto":
        return frame
    return "world" if backend == "udp" or mode == "absolute" and backend == "passthrough" else "head"


def make_input(node, backend):
    from . import world_input as world

    def value(name):
        return node.get_parameter(name).value

    neutral = np.array([[.343, 0., .095]] * 2)
    poses = node.arm_ik.forward_kinematics([0.] * len(node.arm_joint_names))
    if poses[0] is not None:
        neutral = np.array([[p[0, 3], 0., p[2, 3]] for p in poses])
    log = node.get_logger().warn
    wear = load_wear(value("headset_wear"))
    if wear is not None and node.pose_frame != "world":
        raise ValueError("headset_wear:=neck needs pose_frame world")
    stream = world.WorldStream(node.calibration.mode == "absolute",
                               node.xr_controller_command_timeout_sec, neutral,
                               node.pose_frame == "head", log, wear=wear)
    session = os.getenv("G1_SIM_SESSION" if node.simulation else "G1_ROBOT_SESSION")
    trace = os.path.join(os.path.dirname(session), "packets.csv") if session else None
    if backend == "udp":
        source = world.UdpInput(stream, value("udp_port"), trace=trace, log=log)
    elif backend == "passthrough":
        source = world.AdbWorldInput(stream, value("xr_transport"), value("quest_serial"), trace)
    else:
        from .xr_input_adapter import XRInputAdapter
        source = world.WebXRWorldInput(stream, XRInputAdapter(
            True, value("input_mode"), value("display_mode"), value("img_server_ip"),
            node.get_logger()))
    if node.pose_frame == "world":
        node.get_logger().info(
            "Release both grips to arm. " + (
                "Then stand naturally, elbows bent, controllers forward, and hold left X for 1 s"
                if stream.absolute else "Hold left X for 1 s to redo the heading"))
    return source
