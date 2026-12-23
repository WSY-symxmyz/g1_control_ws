"""Real C++ link sender -> UDP -> ROS -> MuJoCo, on loopback. No headset or robot.

Usage: udp_smoke.py [model]
"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from g1_changer_description import grippers
from g1_mujoco_sim.node import Simulator
from g1_xr_teleop import quest_link
from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode

ROOT = Path(__file__).resolve().parents[3] / "android/g1_quest_reader"


def build(out):
    mono = ROOT / "third_party/monocypher"
    subprocess.run(["gcc", "-O2", "-c", mono / "monocypher.c", "-o", out / "m.o"], check=True)
    subprocess.run(["g++", "-std=c++17", "-O2", f"-I{ROOT}/app/src", f"-I{mono}", ROOT / "test_sender.cpp",
                    out / "m.o", "-pthread", "-o", out / "sender"], check=True)
    return out / "sender"


def main():
    domain = int(os.getenv("ROS_DOMAIN_ID", "0"))
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or not 90 <= domain <= 99:
        raise RuntimeError("Use ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=97 (90 to 99 for parallel runs)")
    model = sys.argv[1] if len(sys.argv) > 1 else "both"
    key, port = os.urandom(32), 47100 + domain - 90 + 20
    params = [f"urdf_model:={model}", "simulation:=true", "enable_ik:=true", "enable_gripper:=true",
              "sim_viewer:=false", "enable_xr:=true", "xr_backend:=udp", f"udp_port:={port}",
              "arm_tracking_mode:=auto", "control_rate_hz:=60.0", "ik_max_output_step_rad:=0.16",
              "ik_filter_weights:=[1.0]", "ik_regularization_weight:=0.001", "ik_smooth_weight:=0.01"]
    with tempfile.TemporaryDirectory() as folder:
        sender = build(Path(folder))
        rclpy.init(args=["--ros-args"] + [v for p in params for v in ("-p", p)])
        sim = Simulator()
        with patch.object(quest_link, "load_key", lambda: key):
            xr = G1XRTeleopNode()
        executor = SingleThreadedExecutor()
        executor.add_node(sim)
        executor.add_node(xr)
        quest = subprocess.Popen([str(sender), key.hex(), str(port), "90", "127.0.0.1"],
                                 stdin=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=.005)

        def put(gl=0, gr=0, trig=0, buttons=0, dy=0., yaw=0., flags=-1, gen=1):
            quest.stdin.write(f"{gl} {gr} {trig} {buttons} {dy} {yaw} {flags} {gen}\n")
            quest.stdin.flush()

        def tcp():
            return xr.arm_ik.forward_kinematics(xr._current_positions_for_ik())
        try:
            assert xr.calibration.mode == "absolute" and xr.pose_frame == "world"
            for node in (xr, sim):
                assert all(p.topic_name.startswith(("/g1_sim/", "/rosout", "/parameter_events"))
                           for p in node.publishers)
            spin(1.)
            put(gl=1)
            spin(.3)
            assert not xr.last_safe, "moved without calibration"
            put()
            spin(.2)
            put(buttons=4)
            spin(1.3)
            put()
            spin(.2)
            assert xr.xr_input.stream.operator.calibrated
            start = tcp()
            put(gl=1, trig=1)
            spin(1.2)
            for i in range(60):
                put(gl=1, trig=1, dy=.08 * (i + 1) / 60)
                spin(.017)
            spin(.6)
            left, right = tcp()
            goal = xr.xr_input.get_frame().left_wrist_pose
            error = np.linalg.norm(left[:3, 3] - goal[:3, 3]) * 1000
            rise = (left[2, 3] - start[0][2, 3]) * 1000
            assert xr.last_safe and error < 15 and 60 < rise < 100, (error, rise)
            assert np.linalg.norm(right[:3, 3] - start[1][:3, 3]) < .002
            if "left" in grippers(model):
                assert sim.sim.opening["left"] < 5.1
            # Head motion alone must not move the arm.
            before = tcp()[0][:3, 3]
            worst = 0.
            for i in range(60):
                put(gl=1, trig=1, dy=.08, yaw=.6 * np.sin(i / 8))
                spin(.017)
                worst = max(worst, np.linalg.norm(tcp()[0][:3, 3] - before) * 1000)
            assert worst < 1., worst
            # Release, move away by 4 cm, grip again: smooth and to the same frame.
            put(dy=.08)
            spin(.3)
            put(gl=1, dy=.04)
            last, peak = tcp()[0][:3, 3], 0.
            for _ in range(75):
                spin(.02)
                now = tcp()[0][:3, 3]
                peak = max(peak, np.linalg.norm(now - last) / .02)
                last = now
            goal = xr.xr_input.get_frame().left_wrist_pose
            again = np.linalg.norm(last - goal[:3, 3]) * 1000
            assert again < 15 and peak < .5, (again, peak)
            # Tracking is lost with the arm raised, and the hand returns far below it.
            put(dy=.04)
            spin(.2)
            put(dy=.4)
            spin(.4)
            put(gl=1, dy=.4)
            spin(4.)
            high = tcp()[0][2, 3]
            put(gl=1, dy=.4, flags=255 & ~32)
            spin(.5)
            assert not xr.last_safe
            put()
            spin(.5)
            put(gl=1)
            spin(1.)
            assert xr.last_safe and "approaching" in xr.calibration.message
            put()
            spin(.3)
            held = tcp()[0][:3, 3]
            spin(.3)
            assert np.linalg.norm(tcp()[0][:3, 3] - held) < .002, "release did not stop the approach"
            put(gl=1)
            # Physics state and physics time, so scheduling jitter is excluded.
            def physical():
                q = sim.sim.q
                return xr.arm_ik.forward_kinematics(q)[0][:3, 3], sim.sim.data.time, q
            (last, clock, _), far_peak = physical(), 0.
            for _ in range(300):
                spin(.02)
                now, stamp, q = physical()
                if stamp - clock >= .01:
                    speed = np.linalg.norm(now - last) / (stamp - clock)
                    if speed > far_peak:
                        far_peak, worst_q = speed, (np.abs(sim.sim.dq[:5]).max(), q[:5].round(2), now.round(2))
                    last, clock = now, stamp
            print("peak", round(far_peak, 3), "m/s, joint rad/s, q, tcp", *worst_q)
            goal = xr.xr_input.get_frame().left_wrist_pose
            far = np.linalg.norm(last - goal[:3, 3]) * 1000
            assert far < 15 and far_peak < .5 and high - last[2] > .2, (far, far_peak, high, last)
            put(gl=1, buttons=1)
            spin(.1)
            assert not xr.last_safe
            put(gl=1)
            spin(.2)
            assert not xr.last_safe
            put()
            spin(.2)
            put(gl=1)
            spin(.3)
            assert xr.last_safe
            quest.kill()
            spin(.7)
            assert not xr.last_safe and sim.last_command is None
            print(f"PASS {model}: UDP, calibration gate, absolute error {error:.1f} mm, head "
                  f"{worst:.2f} mm, re-grip {again:.1f} mm at {peak:.2f} m/s, "
                  f"far re-grip {far:.1f} mm at {far_peak:.2f} m/s, stop, loss")
        finally:
            quest.kill()
            quest.wait()
            executor.shutdown()
            xr.destroy_node()
            sim.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
