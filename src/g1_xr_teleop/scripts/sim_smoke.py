"""Offline two-node ROS check. Run in a private localhost-only domain."""
import os
import time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from g1_mujoco_sim.node import Simulator
from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode
from g1_xr_teleop.teleop_types import XRFrame


def main():
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "97":
        raise RuntimeError("Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97")
    rclpy.init(args=["--ros-args", "-p", "simulation:=true", "-p", "enable_ik:=true",
                     "-p", "enable_gripper:=true", "-p", "sim_viewer:=false",
                     "-p", "control_rate_hz:=60.0", "-p", "ik_max_output_step_rad:=0.16",
                     "-p", "ik_filter_weights:=[1.0]", "-p", "ik_regularization_weight:=0.001",
                     "-p", "ik_smooth_weight:=0.01"])
    sim = Simulator()
    xr = G1XRTeleopNode()
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(xr)
    frame = XRFrame(motion_ready=True, left_wrist_pose=np.eye(4), right_wrist_pose=np.eye(4))
    xr.xr_input.get_frame = lambda: frame
    xr.xr_input.gripper_sample = lambda: (time.monotonic(), 1., frame.controller.left_squeeze,
                                         0., 0., frame.controller.right_a_button)

    def spin(seconds):
        stop = time.monotonic() + seconds
        while time.monotonic() < stop:
            executor.spin_once(timeout_sec=.01)
    try:
        spin(.6)
        for node in (sim, xr):
            for publisher in node.publishers:
                assert publisher.topic_name.startswith(("/g1_sim/", "/rosout", "/parameter_events"))
        assert xr.arm_state.has_state and xr.status.lowstate_online
        frame.controller.left_squeeze = 1.
        spin(.15)
        for i in range(30):
            frame.left_wrist_pose[2, 3] += .002
            spin(.02)
        spin(.3)
        q = sim.sim.q
        print("q", q, "grippers", sim.sim.opening, "sim time", sim.sim.data.time)
        assert np.max(abs(q[:5])) > .04 and np.max(abs(q[5:])) < .001
        assert sim.sim.opening["left"] < 5.1 and sim.sim.opening["right"] == 5.4
        frame.controller.left_squeeze = 0.
        spin(.4)
        assert sim.last_command is None
        held = sim.sim.q
        frame.left_wrist_pose[2, 3] += .2
        spin(.25)
        assert np.max(abs(sim.sim.q - held)) < .005
        print("PASS: feedback, topic isolation, relative IK, gripper, release and timeout")
    finally:
        executor.shutdown()
        xr.destroy_node()
        sim.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
