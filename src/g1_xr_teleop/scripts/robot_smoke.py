"""The real hardware controller and launch file against a MuJoCo robot. No hardware.

Usage: robot_smoke.py [payload_scale] [speed_rad_s]. Needs a localhost-only ROS domain 90-99.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from g1_control_msgs.srv import StopArm
from g1_mujoco_sim.fake_robot import FakeRobot, REST, require_isolation
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
from g1_xr_teleop import quest_link
from g1_xr_teleop.clearance import Clearance
from udp_smoke import build


def main():
    require_isolation()
    payload = float(sys.argv[1]) if len(sys.argv) > 1 else 1.
    speed = float(sys.argv[2]) if len(sys.argv) > 2 else .5
    port = 47140 + int(os.environ["ROS_DOMAIN_ID"])
    key = quest_link.load_key().hex()
    rclpy.init()
    robot = FakeRobot("left", payload)
    ik = NativeOptimizationIK("G1ARM5", urdf_model="left")
    peak_v, peak_at, began = [0.], [None], time.monotonic()
    clearance, closest = Clearance("left"), [1.]

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(robot, timeout_sec=.004)
            speeds = np.abs(robot.sim.dq)
            if speeds.max() > peak_v[0]:
                peak_v[0] = float(speeds.max())
                peak_at[0] = (int(speeds.argmax()), round(time.monotonic() - began, 2), robot.sim.q.round(2).tolist())
            closest[0] = min(closest[0], *clearance(robot.sim.q)[0])

    def tcp(side=0):
        return ik.forward_kinematics(robot.sim.q)[side][:3, 3]

    results = {}
    with tempfile.TemporaryDirectory() as folder:
        sender = build(Path(folder))
        log = open(Path(folder) / "log.txt", "w")
        run = dict(stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        controller = subprocess.Popen(["ros2", "launch", "g1_control_interface", "g1_control_interface.launch.py",
                                       "enable_loco:=false", f"arm_speed_rps:={speed}",
                                       "arm_velocity_feedforward:=true"], **run)
        teleop = subprocess.Popen(["ros2", "launch", "g1_xr_teleop", "quest_robot.launch.py", "confirmed:=yes",
                                   f"udp_port:={port}"], **run)
        quest = subprocess.Popen([str(sender), key, str(port), "130", "127.0.0.1"], stdin=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, text=True)

        def put(gl=0, gr=0, buttons=0, up=0., fwd=0., flags=-1, rup=0., rfwd=0., inward=0.):
            quest.stdin.write(f"{gl} {gr} 0 {buttons} {up} 0 {flags} 1 {fwd} {rfwd} {rup} {inward}\n")
            quest.stdin.flush()
        try:
            for _ in range(60):
                spin(.5)
                log.flush()
                if "Quest connected" in Path(log.name).read_text():
                    break
            spin(1.)
            assert robot.commands == 0 and robot.weight == 0, "commands before engagement"
            put(gl=1)
            spin(.5)
            put(buttons=4)
            spin(1.4)
            put()
            spin(.3)
            for i in range(20):
                put(up=.02 * (i + 1), fwd=.0175 * (i + 1))
                spin(.05)
            spin(.4)
            put(gl=1, up=.4, fwd=.35)
            spin(.6)
            assert robot.commands == 0, "engaged from too far away"
            for i in range(20):
                put(up=.4 - .02 * (i + 1), fwd=.35 - .0175 * (i + 1))
                spin(.05)
            spin(.3)
            # From the calibration pose the resting arm comes up slowly. Then release.
            peak_v[0] = 0.
            started = time.monotonic() - began
            put(gl=1)
            spin(6.)
            print("approach peak: joint, seconds after grip, pose", peak_at[0][0], round(peak_at[0][1] - started, 2), peak_at[0][2])
            results["approach_peak_rps"] = round(peak_v[0], 2)
            results["approach_mm"] = round(1e3 * float(np.linalg.norm(tcp() - [.343, .2, .095])), 1)
            put()
            spin(.3)
            # Meet the arm at its rest pose. Target = [.343+fwd, .2, .095+up].
            low = dict(up=-.27, fwd=-.22, rup=-.12, rfwd=-.17)
            for i in range(40):
                put(**{k: v * (i + 1) / 40 for k, v in low.items()})
                spin(.03)
            before = robot.sim.q
            peak_v[0] = 0.
            put(gl=1, gr=1, **low)
            spin(.15)
            results["engage_jump_rad"] = float(np.abs(robot.sim.q - before).max())
            spin(4.)
            # Raise to the calibration pose, then 12 cm above it.
            for i in range(100):
                s = 1 - (i + 1) / 100
                put(gl=1, gr=1, **{k: v * s for k, v in low.items()})
                spin(.05)
            spin(2.5)
            results["neutral_mm"] = [round(1e3 * float(np.linalg.norm(tcp(k) - g)), 1) for k, g in
                                     enumerate(([.343, .2, .095], [.167, -.2, .095]))]
            for i in range(50):
                put(gl=1, gr=1, up=.12 * (i + 1) / 50)
                spin(.05)
            spin(2.)
            results["raised_mm"] = round(1e3 * float(np.linalg.norm(tcp() - [.343, .2, .215])), 1)
            # Release: the arm must stay where it is.
            put(up=.12)
            spin(.3)
            q = robot.sim.q
            spin(3.)
            results["hold_drift_deg"] = round(float(np.degrees(np.abs(robot.sim.q - q).max())), 2)
            put(gl=1, up=.12)
            spin(2.)
            q = robot.sim.q
            put(gl=1, buttons=1, up=.12)
            spin(3.)
            results["right_A_drift_deg"] = round(float(np.degrees(np.abs(robot.sim.q - q).max())), 2)
            put(up=.12)
            spin(.3)
            # Fast 20 cm hand jumps must stay within the controller speed limit.
            put(gl=1, up=.12)
            spin(2.)
            for up in (0., .12, 0., .12):
                put(gl=1, up=up)
                spin(.7)
            # Beyond the box.
            put(gl=1, up=.12, fwd=.0)
            spin(1.5)
            for i in range(40):
                put(gl=1, up=.12, fwd=.3 * (i + 1) / 40)
                spin(.03)
            spin(2.)
            results["reach_x_m"] = round(float(tcp()[0]), 3)
            # Pull the hand across the chest and down the flank, as in the first live run.
            here = np.array([.12, .3, 0.])     # up, forward, inward
            seen = Path(log.name).read_text().count("from contact")
            for goal in ((.18, -.05, .16), (0., -.05, .16), (-.2, -.1, .14), (-.25, -.2, .05), (.1, -.05, .1),
                         (.12, 0., 0.)):
                steps = 40
                for i in range(steps):
                    up, fwd, inward = here + (np.array(goal) - here) * (i + 1) / steps
                    put(gl=1, up=up, inward=inward, fwd=fwd)
                    spin(.05)
                here = np.array(goal)
                spin(1.)
            spin(2.5)
            log.flush()
            text = Path(log.name).read_text()
            results["guard_stops"] = text.count("from contact") - seen
            assert results["guard_stops"] > 0, "contact scenario did not reach the guard"
            assert "tracking jumped" not in text, "synthetic hand moved too fast"
            results["false_stalls"] = text.count("blocked or overloaded")
            results["closest_mm"] = round(closest[0] * 1000, 1)
            results["recovered_mm"] = round(1e3 * float(np.linalg.norm(tcp() - [.343, .2, .215])), 1)
            quest.kill()
            spin(.5)
            q = robot.sim.q
            spin(2.)
            results["link_loss_drift_deg"] = round(float(np.degrees(np.abs(robot.sim.q - q).max())), 2)
            # Teleop process dies: the controller alone keeps the pose.
            os.killpg(teleop.pid, signal.SIGKILL)
            spin(2.)
            results["teleop_crash_drift_deg"] = round(float(np.degrees(np.abs(robot.sim.q - q).max())), 2)
            results["peak_joint_rps"] = round(peak_v[0], 2)
            client = robot.create_client(StopArm, "/g1/arm/stop")
            assert client.wait_for_service(timeout_sec=3.)
            client.call_async(StopArm.Request())
            peak_v[0] = 0.
            spin(5.)
            results["release_peak_rps"] = round(peak_v[0], 2)
            assert robot.weight == 0. and np.abs(robot.sim.q - REST).max() < .1
            assert robot.sport_requests == 0, "sport API was used"
            assert robot.gripper_commands == 0
            ok = (results["engage_jump_rad"] < .03 and results["approach_peak_rps"] < (.75 if speed <= 1. else 1.) and max(results["neutral_mm"]) < 40
                  and results["hold_drift_deg"] < 2 and results["right_A_drift_deg"] < 3
                  and results["link_loss_drift_deg"] < 2 and results["teleop_crash_drift_deg"] < 10
                  and results["peak_joint_rps"] < max(1.2, 1.6 * speed)
                  and results["false_stalls"] == 0 and results["closest_mm"] > 1 and results["recovered_mm"] < 40)
            print("PASS" if ok else "FAIL", "payload", payload, "speed", speed, results)
        except AssertionError:
            log.flush()
            print("FAIL", payload, results, tcp(), tcp(1), robot.commands)
            print("\n".join(Path(log.name).read_text().splitlines()[-25:]))
            raise
        finally:
            for p in (quest, teleop, controller):
                try:
                    os.killpg(p.pid, signal.SIGINT) if p is not quest else p.kill()
                except ProcessLookupError:
                    pass
            spin(1.5)
            robot.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    # DDS teardown inside this test process can hang after the result is known.
    code = 1
    try:
        main()
        code = 0
    except BaseException:
        import traceback
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
