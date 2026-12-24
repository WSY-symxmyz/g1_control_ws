"""One focused scenario per Phase 12 and 13 feature, on the real hardware programs.

The C++ controller, the hardware launch file and the APK link code run against a
MuJoCo robot in a private ROS domain. Usage: feature_smoke.py SCENARIO
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy

from g1_mujoco_sim.fake_robot import FakeRobot, require_isolation
from g1_xr_teleop import quest_link
from g1_xr_teleop.clearance import Clearance
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
from udp_smoke import build

NEUTRAL = np.array([[.343, .2, .095], [.167, -.2, .095]])


class Rig:
    def __init__(self, folder, speed=.5, payload=1., friction=.5, teleop=(), proxy=None, stiction=1.,
                 smooth=os.environ.get("G1_SMOOTH") == "1"):
        self.folder = Path(folder)
        self.robot = FakeRobot("left", payload, friction, stiction=stiction)
        self.ik = NativeOptimizationIK("G1ARM5", urdf_model="left")
        self.clearance = Clearance("left")
        self.log = open(self.folder / "log.txt", "w")
        self.session = self.folder / "session.jsonl"
        env = dict(os.environ, G1_ROBOT_SESSION=str(self.session))
        run = dict(stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        port = 47140 + int(os.environ["ROS_DOMAIN_ID"])
        self.controller = subprocess.Popen(
            ["ros2", "launch", "g1_control_interface", "g1_control_interface.launch.py", "enable_loco:=false",
             f"arm_speed_rps:={float(speed)}", "arm_velocity_feedforward:=true",
             f"arm_smooth:={str(smooth).lower()}"], **run)
        self.teleop = subprocess.Popen(["ros2", "launch", "g1_xr_teleop", "quest_robot.launch.py",
                                        "confirmed:=yes", f"udp_port:={port}", *teleop,
                                        *os.environ.get("G1_TELEOP_ARGS", "").split()], **run)
        self.proxy = proxy(port) if proxy else None
        self.quest = subprocess.Popen(
            [str(build(self.folder)), quest_link.load_key().hex(), str(self.proxy.port if self.proxy else port),
             "190", "127.0.0.1"], stdin=subprocess.PIPE, stdout=open(self.folder / "haptic.txt", "w"),
            stderr=subprocess.DEVNULL, text=True)
        self.hand = dict(gl=0, gr=0, trig=0., buttons=0, up=0., flags=-1, fwd=0., rfwd=0., rup=0., inward=0., rin=0.)
        self.watch = dict(speed=0., closest=1., slew=0., torque=0.)
        self.last_cmd, self.count = None, 0
        for _ in range(60):
            self.spin(.5)
            if "Quest connected" in self.text():
                break
        self.spin(1.)

    def text(self):
        self.log.flush()
        return (self.folder / "log.txt").read_text()

    def spin(self, seconds, each=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.robot, timeout_sec=.004)
            w, r = self.watch, self.robot
            w["speed"] = max(w["speed"], float(np.abs(r.sim.dq).max()))
            w["torque"] = max(w["torque"], float(np.abs(r.plant.tau).max()))
            if r.commands != self.count and r.weight == 1.:
                if self.last_cmd is not None and r.commands == self.count + 1:
                    w["slew"] = max(w["slew"], float(np.abs(r.q_cmd - self.last_cmd).max()) / .02)
                self.last_cmd, self.count = r.q_cmd.copy(), r.commands
            w["closest"] = min(w["closest"], *self.clearance(r.sim.q)[0])
            if each:
                each()

    def reset_watch(self):
        self.watch.update(speed=0., closest=1., slew=0., torque=0.)

    def put(self, **change):
        self.hand.update(change)
        h = self.hand
        self.quest.stdin.write(f"{h['gl']} {h['gr']} {h['trig']} {h['buttons']} {h['up']} 0 {h['flags']} 1 "
                               f"{h['fwd']} {h['rfwd']} {h['rup']} {h['inward']} {h['rin']}\n")
        self.quest.stdin.flush()

    def move(self, seconds, **goal):
        start = {k: self.hand[k] for k in goal}
        steps = max(1, round(seconds / .03))
        for i in range(steps):
            u = (i + 1) / steps
            u = u * u * (3 - 2 * u)
            self.put(**{k: start[k] + (v - start[k]) * u for k, v in goal.items()})
            self.spin(.03)

    def tcp(self, side=0):
        return self.ik.forward_kinematics(self.robot.sim.q)[side][:3, 3]

    def goal(self, side=0):
        h = self.hand
        offset = ([h["fwd"], -h["inward"], h["up"]], [h["rfwd"], h["rin"], h["rup"]])[side]
        return NEUTRAL[side] + offset

    def error(self, side=0):
        return float(np.linalg.norm(self.tcp(side) - self.goal(side)) * 1e3)

    def start(self, right=False, settle=7.):
        self.put(buttons=4)
        self.spin(1.4)
        self.put(buttons=0)
        self.spin(.3)
        self.put(gl=1, gr=int(right))
        self.spin(settle)

    def close(self):
        self.quest.kill()
        for p in (self.teleop, self.controller):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        end = time.monotonic() + 8
        while time.monotonic() < end and (self.teleop.poll() is None or self.controller.poll() is None):
            rclpy.spin_once(self.robot, timeout_sec=.01)
        for p in (self.teleop, self.controller):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
        if self.proxy:
            self.proxy.close()
        self.robot.destroy_node()


CHECKS = []


def check(name, ok, detail):
    CHECKS.append(bool(ok))
    print(f"  {'ok  ' if ok else 'FAIL'} {name}: {detail}", flush=True)


def gravity(folder, scale):
    """Can the left arm be raised by the 3 Nm position window alone?"""
    r = Rig(folder, .5, teleop=(f"gravity_scale:={scale}",))
    r.start(settle=9.)
    r.move(3., up=.2, fwd=.05)
    r.spin(4.)
    lead = float(np.abs(r.robot.q_cmd - r.robot.sim.q)[:5].max())
    return r, r.error(), lead, float(np.abs(r.robot.plant.tau[:5]).max())


def scenario_gravity_on(folder):
    r, error, lead, tau = gravity(folder, 1.)
    check("raised with gravity compensation", error < 15, f"error {error:.1f} mm, motor {tau:.1f} Nm, "
          f"position part {60 * lead:.1f} Nm")
    return r


def scenario_gravity_off(folder):
    r, error, lead, tau = gravity(folder, 0.)
    check("without compensation the arm cannot get there", error > 40,
          f"error {error:.0f} mm, motor {tau:.1f} Nm, position part {60 * lead:.1f} Nm")
    return r


def scenario_speed(folder, speed, limit):
    r = Rig(folder, speed)
    r.start(right=True)
    r.reset_watch()
    for up in (.15, -.1, .15, -.1):
        r.move(.35, up=up, rup=up)
        r.spin(.5)
    r.spin(1.)
    w = r.watch
    check(f"asked {speed} rad/s, commanded slew at most {limit}", .8 * limit < w["slew"] <= limit * 1.02,
          f"commanded {w['slew']:.2f}, measured {w['speed']:.2f} rad/s")
    check("motor torque", w["torque"] < 15, f"{w['torque']:.1f} Nm")
    r.spin(2.)
    check("settles", r.error() < 10, f"{r.error():.1f} mm")
    return r


def scenario_obstacle(folder):
    r = Rig(folder, 1.)
    r.start()
    model, joint = r.robot.sim.model, r.robot.sim.model.joint("left_shoulder_pitch_joint").id
    limits = model.jnt_range[joint].copy()
    model.jnt_range[joint, 0] = r.robot.sim.q[0] - .12     # A wall above the arm
    r.reset_watch()
    r.move(1.5, up=.25)
    began, relaxed = time.monotonic(), None
    while time.monotonic() - began < 6 and relaxed is None:
        r.spin(.05)
        if "was relaxed" in r.text():
            relaxed = time.monotonic() - began
    r.spin(1.)
    push = abs(float(r.robot.q_cmd[0] - r.robot.sim.q[0])) * 60
    check("blocked arm is relaxed", relaxed is not None and relaxed < 4, f"after {relaxed} s")
    check("push is removed", push < 1., f"{push:.2f} Nm left, peak motor {r.watch['torque']:.1f} Nm")
    stay = r.robot.sim.q
    r.move(1., up=.1)
    r.spin(1.)
    check("stays relaxed until release", np.abs(r.robot.sim.q - stay).max() < .02,
          f"moved {np.degrees(np.abs(r.robot.sim.q - stay).max()):.2f} deg")
    model.jnt_range[joint] = limits
    r.put(gl=0)
    r.spin(.4)
    r.put(gl=1)
    r.spin(5.)
    check("resumes after release", r.error() < 15, f"{r.error():.1f} mm")
    haptic = (r.folder / "haptic.txt").read_text().split("\n")
    check("stop vibration sent", any(x.split()[2:] == ["4", "1"] for x in haptic if x), f"{haptic[:8]}")
    return r


def scenario_payload(folder):
    r = Rig(folder, 1., friction=.8)
    r.start()
    r.move(1.5, up=.1)
    r.spin(2.)
    base = r.error()
    rows = []
    for load in (1.25, 1.5, 1.75):
        r.robot.plant.payload = load
        r.spin(2.)
        hold = r.error()
        r.move(1.5, up=.2)
        r.move(1.5, up=0.)
        r.move(1.5, up=.1)
        r.spin(2.)
        rows.append((load, round(hold, 1), round(r.error(), 1)))
    check("unexpected load only adds a bounded error", max(x[2] for x in rows) < 60,
          f"no load {base:.1f} mm, (load, holding, after moving) {rows}")
    check("no false stall", "was relaxed" not in r.text(), "loads up to 1.75 times")
    q = r.robot.sim.q
    r.put(gl=0)
    r.spin(3.)
    drift = np.degrees(np.abs(r.robot.sim.q - q).max())
    check("released arm still holds the load", drift < 3, f"{drift:.2f} deg")
    return r


def scenario_feedback_loss(folder):
    r = Rig(folder, 1.)
    r.start()
    r.move(1., up=.1)
    publish = r.robot.pub.publish
    for gap in (.08, .6):
        r.reset_watch()
        before = r.robot.sim.q
        r.robot.pub.publish = lambda msg: None
        r.move(gap, up=.1 + gap * .1)
        frozen = r.robot.sim.q
        r.robot.pub.publish = publish
        r.spin(1.5)
        check(f"robot feedback lost for {gap:.2f} s", r.watch["speed"] < 1.7 and np.abs(frozen - before).max() < .12,
              f"peak {r.watch['speed']:.2f} rad/s, moved {np.degrees(np.abs(frozen - before).max()):.1f} deg meanwhile")
        if gap > .25:
            held = r.robot.sim.q
            r.move(1., up=0.)
            check("held grip does not resume by itself", np.abs(r.robot.sim.q - held).max() < .03
                  and "feedback lost" in r.text(), f"{np.degrees(np.abs(r.robot.sim.q - held).max()):.2f} deg")
        r.put(gl=0)
        r.spin(.4)
        r.put(gl=1)
        r.spin(4.)
    check("works afterwards", r.error() < 15, f"{r.error():.1f} mm")
    return r


def scenario_network(folder):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "test"))
    from test_quest_link import Proxy
    rng = np.random.default_rng(4)
    window = [np.inf, 0.]

    def impair(up, data):
        now = time.monotonic()
        if window[0] <= now < window[1]:
            return [window[1] - now]
        return [] if up and rng.random() < .05 else [rng.uniform(.001, .04)]
    r = Rig(folder, 1., proxy=lambda port: Proxy(port, impair))
    r.start()
    r.reset_watch()
    for up in (.12, 0., .12, 0.):
        r.move(1.2, up=up)
    r.spin(2.)
    text = r.text()
    check("5% loss with 1 to 40 ms jitter", "Input stopped" not in text and r.error() < 15,
          f"error {r.error():.1f} mm, no stop")
    window[:] = time.monotonic(), time.monotonic() + .5
    r.reset_watch()
    r.move(.5, up=.12)
    r.spin(1.)
    check("0.5 s stall stops and stays stopped", "older than timeout" in r.text(), f"peak {r.watch['speed']:.2f} rad/s")
    held = r.robot.sim.q
    r.spin(1.)
    check("no motion while still gripping", np.abs(r.robot.sim.q - held).max() < .02,
          f"{np.degrees(np.abs(r.robot.sim.q - held).max()):.2f} deg")
    r.put(gl=0)
    r.spin(.4)
    r.put(gl=1)
    r.spin(4.)
    check("re-grip works", r.error() < 15, f"{r.error():.1f} mm")
    return r


def scenario_independent(folder):
    r = Rig(folder, 1.)
    r.start(right=True)
    r.put(gr=0)
    r.spin(.5)

    def stroke():
        r.move(1., up=0.)
        r.spin(2.)
        error = []
        for up in (.12, 0., .12, 0.):
            r.move(.8, up=up)
            error.append(r.error())
        return float(np.mean(error))
    alone = stroke()
    r.put(gr=1)
    r.spin(1.5)
    r.move(1.2, rfwd=.4, rup=.3)       # Far outside the short right arm's reach
    r.spin(1.)
    together = stroke()
    check("left arm unaffected by an unreachable right target", together < alone * 1.3 + 3,
          f"moving error alone {alone:.1f} mm, together {together:.1f} mm")
    return r


def scenario_gripper(folder):
    r = Rig(folder, .5, teleop=("enable_gripper:=true",))
    jaw = r.robot.sim.opening
    r.spin(1.)
    first = jaw["left"]
    check("gripper keeps its position before a grip", abs(first - 5.4) < .1, f"{first:.2f} rad")
    r.start(settle=6.)
    r.put(trig=1.)
    r.spin(2.)
    half = jaw["left"]
    r.put(gl=0)
    r.spin(1.5)
    check("releasing the grip holds the jaw", abs(jaw["left"] - half) < .25, f"{half:.2f} to {jaw['left']:.2f} rad")
    r.put(gl=1)
    r.spin(6.)
    check("closes fully", jaw["left"] < .1, f"{jaw['left']:.2f} rad")
    r.put(trig=0.)
    r.spin(1.5)
    r.put(buttons=1)
    r.spin(.3)
    stopped = jaw["left"]
    r.spin(1.5)
    check("right A stops the jaw", abs(jaw["left"] - stopped) < .1, f"{stopped:.2f} to {jaw['left']:.2f} rad")
    check("right side has no gripper commands", "right" not in jaw, str(list(jaw)))
    return r


def scenario_clap(folder):
    """Hands driven through each other and into the body at the fastest setting."""
    r = Rig(folder, 1.5, payload=1.25, friction=.8)
    r.start(right=True, settle=8.)
    # Both tips to the same forward distance, then cross the midline.
    r.move(1.5, rfwd=.17)
    r.reset_watch()
    for depth in (.2, .3, .35):
        r.move(.8, inward=depth, rin=depth)
        r.spin(1.)
        r.move(.8, inward=0., rin=0.)
        r.spin(.6)
    check("crossed hands never touch", r.watch["closest"] > .001, f"closest {r.watch['closest'] * 1e3:.1f} mm")
    r.reset_watch()
    r.move(1., inward=.2, fwd=-.25, up=-.1)
    r.spin(1.)
    check("hand pulled into the belly", r.watch["closest"] > .001, f"closest {r.watch['closest'] * 1e3:.1f} mm")
    # Lose the link exactly while the arm slides along the body.
    r.put(flags=0)
    q = r.robot.sim.q
    r.spin(2.)
    check("link lost while sliding", r.watch["closest"] > .001 and np.abs(r.robot.sim.q - q).max() < .12,
          f"closest {r.watch['closest'] * 1e3:.1f} mm, drift {np.degrees(np.abs(r.robot.sim.q - q).max()):.1f} deg")
    r.put(flags=-1, gl=0, gr=0)
    r.spin(.4)
    r.move(1.5, inward=0., fwd=0., up=0., rfwd=0.)
    r.put(gl=1, gr=1)
    r.spin(6.)
    check("both arms recover", max(r.error(0), r.error(1)) < 20, f"{r.error(0):.1f}, {r.error(1):.1f} mm")
    return r


def scenario_reach(folder):
    """Straight, raised and close to the body, as in the first simulated session."""
    r = Rig(folder, .5, payload=1., friction=.8)
    r.start(right=True, settle=8.)
    r.reset_watch()
    r.move(2.5, fwd=.13, rfwd=.13, up=.2, rup=.2)
    r.spin(3.)
    check("near full reach", r.error() < 15, f"left {r.error():.1f} mm")
    r.move(2.5, fwd=.32, rfwd=.32)              # Beyond both arms
    r.spin(3.)
    q = r.robot.sim.q
    r.spin(2.)
    check("steady while the hand is out of reach", np.abs(r.robot.sim.q - q).max() < .03 and r.tcp()[0] > .46,
          f"left x {r.tcp()[0]:.3f} m, moved {np.degrees(np.abs(r.robot.sim.q - q).max()):.2f} deg")
    r.move(3., fwd=.05, rfwd=.05, up=.5, rup=.5)
    r.spin(4.)
    check("raised above the head", r.tcp()[2] > .5, f"left z {r.tcp()[2]:.3f} m, error {r.error():.0f} mm")
    q = r.robot.sim.q
    r.put(gl=0, gr=0)
    r.spin(3.)
    check("raised arm holds after release", np.abs(r.robot.sim.q - q).max() < .05,
          f"{np.degrees(np.abs(r.robot.sim.q - q).max()):.2f} deg")
    r.put(gl=1, gr=1)
    r.spin(2.)
    r.move(4., fwd=0., rfwd=0., up=0., rup=0.)
    r.spin(3.)
    check("back at the calibration pose", r.error() < 15, f"left {r.error():.1f} mm")
    r.move(3., fwd=-.06, inward=.19)
    r.spin(3.)
    check("hand on the midline before the chest", r.error() < 25, f"left {r.error():.1f} mm, tip {r.tcp().round(3)}")
    # The sender keeps the gripper pointing forward, so the tool cannot fit any closer.
    r.move(3., fwd=-.18)
    r.spin(2.)
    r.move(3., fwd=0., inward=0.)
    r.spin(3.)
    check("leaves the body", r.error() < 15, f"left {r.error():.1f} mm")
    w = r.watch
    check("no contact", w["closest"] > .001, f"closest {w['closest'] * 1e3:.1f} mm, torque {w['torque']:.1f} Nm, "
          f"speed {w['speed']:.2f} rad/s")
    return r


def scenario_smooth(folder, smooth=True):
    """Slow strokes against the friction of the real robot, then a hold and a wall."""
    from g1_mujoco_sim.twin import REAL_FRICTION, STICTION_RATIO
    r = Rig(folder, 1., friction=REAL_FRICTION, stiction=STICTION_RATIO, smooth=smooth)
    r.start(right=True, settle=8.)
    q, at = [], []
    began = time.monotonic()

    def sample():
        q.append(r.robot.sim.q[[0, 3]])
        at.append(time.monotonic() - began)
    for up in (.15, 0., .15, 0.):
        steps = 130
        first = r.hand["up"]
        for i in range(steps):                                  # Constant slow speed, 4 s each way
            r.put(up=first + (up - first) * (i + 1) / steps, rup=first + (up - first) * (i + 1) / steps)
            r.spin(.03, sample)
    grid = np.arange(.5, at[-1] - .5, .01)
    path = np.stack([np.interp(grid, at, c) for c in np.array(q).T], 1)
    paused = []
    for c in path.T:
        fast = np.convolve(np.gradient(c, .01), np.ones(10) / 10, "same")
        slow = np.convolve(np.gradient(c, .01), np.ones(80) / 80, "same")
        use = np.abs(slow) > .04
        paused.append(100 * np.mean((np.sign(slow) * fast)[use] < .2 * np.abs(slow)[use]))
    print("  paused %: shoulder pitch, elbow", np.round(paused, 1), flush=True)
    check("slow motion does not stick" if smooth else "stick-slip is reproduced without compensation",
          max(paused) < 8 if smooth else max(paused) > 8, f"{np.round(paused, 1)} %")
    r.spin(2.)
    r.reset_watch()
    r.spin(3.)
    check("quiet at rest", r.watch["speed"] < .15, f"peak {r.watch['speed']:.3f} rad/s, error {r.error():.1f} mm")
    return r


def scenario_fast(folder):
    """The boldest hardware setting: fast tier, 5 mm, compensation, real friction."""
    from g1_mujoco_sim.twin import REAL_FRICTION, STICTION_RATIO
    r = Rig(folder, 1.5, friction=REAL_FRICTION, stiction=STICTION_RATIO, smooth=True)
    r.start(right=True, settle=8.)
    r.reset_watch()
    error = []
    for up in (.2, -.1, .2, -.1, .2, 0.):                       # About 0.6 m/s peak
        r.move(.8, up=up, rup=up)
        error.append(r.error())
    r.spin(1.5)
    check("settles after fast strokes", r.error() < 10, f"{r.error():.1f} mm, moving about {np.mean(error):.0f} mm")
    r.move(1.5, rfwd=.17)
    for depth in (.2, .35):
        r.move(.8, inward=depth, rin=depth)
        r.spin(.8)
        r.move(.8, inward=0., rin=0.)
        r.spin(.5)
    r.move(1., inward=.2, fwd=-.25, up=-.1)
    r.spin(1.)
    q = r.robot.sim.q
    r.put(gl=0, gr=0)
    r.spin(2.)
    check("stops on release beside the body", np.abs(r.robot.sim.q - q).max() < .12,
          f"{np.degrees(np.abs(r.robot.sim.q - q).max()):.1f} deg")
    w = r.watch
    check("no contact", w["closest"] > .001, f"closest {w['closest'] * 1e3:.1f} mm")
    check("speed and torque stay bounded", w["speed"] < 2.6 and w["torque"] < 14,
          f"{w['speed']:.2f} rad/s, {w['torque']:.1f} Nm, order {w['slew']:.2f} rad/s")
    return r


def scenario_soak(folder):
    """One minute of continuous two-arm motion at the fastest setting."""
    r = Rig(folder, 1.5, payload=1.1, friction=.8)
    r.start(right=True, settle=8.)
    r.reset_watch()
    rng = np.random.default_rng(8)
    began, stops = time.monotonic(), r.text().count("Input stopped")
    while time.monotonic() - began < 60:
        r.move(rng.uniform(.5, 1.5), up=rng.uniform(-.2, .25), fwd=rng.uniform(-.12, .08), inward=rng.uniform(-.15, .16),
               rup=rng.uniform(-.2, .25), rfwd=rng.uniform(-.05, .12), rin=rng.uniform(-.15, .16))
    r.move(1., up=0., fwd=0., inward=0., rup=0., rfwd=0., rin=0.)
    r.spin(3.)
    text = r.text()
    check("no unexpected stop", text.count("Input stopped") == stops and "was relaxed" not in text
          and "jump" not in text, f"closest {r.watch['closest'] * 1e3:.1f} mm, peak {r.watch['speed']:.2f} rad/s, "
          f"{r.watch['torque']:.1f} Nm")
    check("clearance", r.watch["closest"] > .001, "")
    check("ends on target", max(r.error(0), r.error(1)) < 15, f"{r.error(0):.1f}, {r.error(1):.1f} mm")
    rows = [json.loads(x) for x in r.session.read_text().splitlines() if x.startswith('{"tick"') and x.endswith("}")]
    work = [x["compute_ms"] for x in rows if x["command"]]
    period = np.diff([x["tick"] for x in rows if x["command"]]) * 1e3
    check("control loop keeps up", np.percentile(period, 99) < 25 and np.percentile(work, 95) < 16.7,
          f"compute p50 {np.median(work):.1f}, p95 {np.percentile(work, 95):.1f}, p99 {np.percentile(work, 99):.1f} ms, "
          f"period p99 {np.percentile(period, 99):.1f}, max {period.max():.1f} ms")
    return r


def scenario_protocol(folder):
    """The recommended operator motions, recorded and evaluated with known answers."""
    root = Path(__file__).resolve().parents[3]
    out = Path(os.environ.get("G1_PROTOCOL_OUT", folder))
    payload, friction = float(os.environ.get("G1_PAYLOAD", 1.)), float(os.environ.get("G1_FRICTION", .8))
    r = Rig(folder, .5, payload=payload, friction=friction)
    recorder = subprocess.Popen([sys.executable, str(root / "scripts/quest_robot_log.py"), str(out / "robot.csv")])
    r.spin(1.)
    r.start(settle=9.)
    for pose in (dict(fwd=0., up=0., inward=0.), dict(up=.1), dict(up=.2), dict(up=0., inward=-.12),
                 dict(inward=0., fwd=.05), dict(fwd=0., up=-.08), dict(up=0.)):
        r.move(2.5, **pose)
        r.spin(4.)
    for _ in range(3):
        r.move(4., up=.15)
        r.spin(1.)
        r.move(4., up=0.)
        r.spin(1.)
    r.put(gl=0)
    r.spin(1.)
    recorder.send_signal(signal.SIGINT)
    recorder.wait(5)
    if out != Path(folder):
        (out / "session.jsonl").write_text(r.session.read_text())
    text = subprocess.run([sys.executable, str(root / "scripts/quest_robot_eval.py"), str(out)],
                          capture_output=True, text=True)
    print(text.stdout, text.stderr[-600:] if text.returncode else "")
    left = json.loads((out / "evaluation.json").read_text())["left"]
    pitch, elbow = left["joints"]["shoulder pitch"], left["joints"]["elbow"]
    check("holds found", left["holds"] >= 7, str(left["holds"]))
    check("friction recovered", abs(pitch["friction_Nm"] - friction) < .3 and abs(elbow["friction_Nm"] - friction) < .3,
          f"true {friction}, shoulder {pitch['friction_Nm']}, elbow {elbow['friction_Nm']}")
    check("load recovered", abs(pitch.get("load_scale", 0) - payload) < .08, f"true {payload}, {pitch.get('load_scale')}")
    return r


SCENARIOS = {name[9:]: f for name, f in globals().items() if name.startswith("scenario_")}
del SCENARIOS["speed"]
SCENARIOS["rough"] = lambda folder: scenario_smooth(folder, False)
for value, limit in ((.5, .5), (1., 1.), (1.5, 1.5), (5., 1.5)):
    SCENARIOS[f"speed_{value:g}"] = lambda folder, v=value, m=limit: scenario_speed(folder, v, m)


def main():
    require_isolation()
    name = sys.argv[1] if len(sys.argv) > 1 else ""
    if name not in SCENARIOS:
        raise SystemExit("Scenarios: " + " ".join(sorted(SCENARIOS)))
    rclpy.init()
    with tempfile.TemporaryDirectory() as folder:
        print(name, flush=True)
        rig = SCENARIOS[name](folder)
        check("nothing sent to the locomotion API", rig.robot.sport_requests == 0, f"{rig.robot.sport_requests}")
        errors = [x for x in rig.text().splitlines() if "Traceback" in x or "[ERROR]" in x and "was relaxed" not in x
                  and "feedback lost" not in x]
        check("no jump stop", "arm target jump" not in rig.text(), "IK lead stays inside the safety gate")
        check("no program errors", not errors, errors[:2])
        if not all(CHECKS):
            print("\n".join(x[-200:] for x in rig.text().splitlines()[-25:]))
        rig.close()
    rclpy.try_shutdown()
    print("PASS" if all(CHECKS) else "FAIL", name, f"{sum(CHECKS)}/{len(CHECKS)}", flush=True)
    sys.exit(0 if all(CHECKS) else 1)


if __name__ == "__main__":
    main()
