"""Offline native packet -> ROS -> MuJoCo smoke test. Never calls adb."""
import os
import threading
import time
from unittest.mock import patch

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from g1_mujoco_sim.node import Simulator
from g1_xr_teleop.native_input import NativeInput, Stream
from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode


class Synthetic(NativeInput):
    def __init__(self, *args):
        self.stream = Stream()
        self.lock = threading.Lock()

    def close(self):
        pass

    def send(self, y, grip, stop=False):
        line = (f"l:1 0 0 -0.2 0 1 0 {y} 0 0 1 -0.45 0 0 0 1 |"
                "r:1 0 0 0.2 0 1 0 -0.1 0 0 1 -0.45 0 0 0 1 &"
                f"R,{'A,' if stop else ''}rightJS 0 0,rightTrig 0,rightGrip 0,"
                f"L,leftJS 0 0,leftTrig 1,leftGrip {grip}")
        self.stream.accept(line, time.monotonic())


def main():
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "97":
        raise RuntimeError("Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97")
    params = ["simulation:=true", "enable_ik:=true", "enable_gripper:=true",
              "sim_viewer:=false", "enable_xr:=true", "xr_backend:=native",
              "control_rate_hz:=60.0", "ik_filter_weights:=[1.0]",
              "ik_regularization_weight:=0.001", "ik_smooth_weight:=0.01"]
    rclpy.init(args=["--ros-args"] + [v for p in params for v in ("-p", p)])
    sim = Simulator()
    with patch("g1_xr_teleop.native_input.NativeInput", Synthetic):
        xr = G1XRTeleopNode()
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(xr)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.005)
    try:
        for node in (xr, sim):
            assert all(p.topic_name.startswith(("/g1_sim/", "/rosout", "/parameter_events"))
                       for p in node.publishers)
        for i in range(100):
            xr.xr_input.send(-.1+min(.06, max(0, i-45)*.002), float(i>=40))
            spin(.015)
        assert xr.last_safe and np.max(abs(sim.sim.q[:5])) > .04
        assert np.max(abs(sim.sim.q[5:])) < .001
        assert sim.sim.opening["left"] < 5.1 and sim.sim.opening["right"] == 5.4
        xr.xr_input.send(-.04, 1., True)
        spin(.08)
        assert not xr.last_safe
        xr.xr_input.send(-.04, 1.)
        spin(.05)
        assert not xr.last_safe
        xr.xr_input.send(-.04, 0.)
        spin(.08)
        xr.xr_input.send(-.04, 1.)
        spin(.08)
        assert xr.last_safe
        spin(.65)
        assert not xr.last_safe and sim.last_command is None
        print("PASS: native packets, IK, gripper, right A, re-arm, timeout, isolation")
    finally:
        executor.shutdown()
        xr.destroy_node()
        sim.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
