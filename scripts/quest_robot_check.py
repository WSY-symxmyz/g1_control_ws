"""Read-only hardware preflight. Creates subscriptions only, never a publisher."""
import json
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_api.msg import Response
from unitree_go.msg import MotorCmds, MotorStates
from unitree_hg.msg import LowCmd, LowState

from g1_changer_description import grippers
from g1_changer_description.arms import Gravity
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK

MOTORS = [15, 16, 17, 18, 19, 22, 23, 24, 25, 26]


def main():
    model, use_gripper = sys.argv[1], sys.argv[2] == "true"
    rclpy.init()
    node = Node("g1_quest_preflight", enable_rosout=False, start_parameter_services=False)
    seen = {}

    def keep(name):
        def callback(msg):
            entry = seen.setdefault(name, [0, None])
            entry[0] += 1
            entry[1] = msg
            if name == "api" and msg.header.identity.api_id == 7001:
                seen["fsm"] = [1, msg]
        return callback
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(LowState, "/lowstate", keep("state"), qos)
    node.create_subscription(LowCmd, "/arm_sdk", keep("arm_sdk"), qos)
    node.create_subscription(Response, "/api/sport/response", keep("api"), qos)
    for side in ("left", "right"):
        node.create_subscription(MotorStates, f"/dex1/{side}/state", keep("dex_" + side), qos)
        node.create_subscription(MotorCmds, f"/dex1/{side}/cmd", keep("cmd_" + side), qos)
    end = time.monotonic() + 4
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    controllers = node.count_publishers("/g1/state/arm")
    node.destroy_node()
    rclpy.shutdown()

    bad, warn = [], []
    if seen.get("state", [0])[0] < 200:
        bad.append("No steady /lowstate. Check the robot, the cable and 192.168.123.x")
    if "arm_sdk" in seen:
        bad.append("Another program is sending /arm_sdk commands. Stop it first")
    if controllers:
        bad.append("Another g1_control_interface is running")
    if not bad:
        m = seen["state"][1]
        q = np.array([m.motor_state[i].q for i in MOTORS])
        tau = np.array([m.motor_state[i].tau_est for i in MOTORS])
        hot = max(max(m.motor_state[i].temperature) for i in MOTORS)
        rpy = np.degrees(m.imu_state.rpy)
        expected = Gravity(model).compute(q)
        tcp = NativeOptimizationIK("G1ARM5", urdf_model=model).forward_kinematics(q)
        print(f"Robot online. Tilt {rpy[0]:.1f}, {rpy[1]:.1f} deg. Hottest arm motor {hot} C")
        print("Left / right TCP (m):", tcp[0][:3, 3].round(2), tcp[1][:3, 3].round(2))
        error = np.abs(tau - expected).max()
        print(f"Largest difference between measured and modelled arm torque: {error:.2f} Nm")
        if not np.isfinite(q).all() or np.abs(rpy[:2]).max() > 15:
            bad.append("Robot is tilted or its state is invalid")
        if hot > 70:
            bad.append("An arm motor is too hot")
        if error > 2.5:
            bad.append(f"Arm torques do not match model '{model}'. Check the installed tools")
        fsm = None
        if "fsm" in seen:
            try:
                fsm = json.loads(seen["fsm"][1].data).get("data")
            except (ValueError, AttributeError):
                pass
        print("FSM:", "unknown" if fsm is None else fsm, "(read passively)")
        if fsm != 500:
            warn.append("FSM is not confirmed as 500. This program will not change it. "
                        "Put the robot in its normal standing mode with the remote")
        for side in ("left", "right"):
            present, wanted = "dex_" + side in seen, side in grippers(model)
            if present != wanted:
                (bad if use_gripper else warn).append(
                    f"{side} gripper service is {'online' if present else 'offline'}, unlike model '{model}'")
        if "dex_left" in seen and seen["dex_left"][1].states:
            print(f"Left gripper position {seen['dex_left'][1].states[0].q:.2f} rad")
        if use_gripper and any("cmd_" + s in seen for s in ("left", "right")):
            bad.append("Another program is commanding a gripper")
    for text in warn:
        print("WARNING:", text)
    for text in bad:
        print("STOP:", text)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
