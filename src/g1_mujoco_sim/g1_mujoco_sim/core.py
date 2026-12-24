"""Free-space arm dynamics. All non-arm joints except finger sliders are welded."""
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from g1_changer_description import ARM_NAMES, SHARE, SIDES, grippers, model_path
from g1_changer_description.arms import Gravity


def compile_model(config):
    root = ET.parse(model_path(config)).getroot()
    for joint in root.findall("joint"):
        if joint.get("name") not in ARM_NAMES and joint.get("type") != "prismatic":
            joint.set("type", "fixed")
            for child in list(joint):
                if child.tag not in ("origin", "parent", "child"):
                    joint.remove(child)
    options = ET.SubElement(root, "mujoco")
    ET.SubElement(options, "compiler", meshdir=str(SHARE / "meshes"),
                  strippath="true", fusestatic="false", discardvisual="false")
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model.opt.timestep = 0.001
    # Convex hulls of the original STL meshes overlap even at rest.
    model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    return model


TRACKING = ("baseline", "interpolated", "velocity")


class ArmSimulation:
    def __init__(self, config, reference="actual", scale=1., speed=4.,
                 tracking="velocity"):
        if tracking not in TRACKING:
            raise ValueError("Invalid simulation tracking mode")
        self.tracking = tracking
        if reference not in ("actual", "target") or not 0 <= scale <= 1 or not 0 < speed <= 10:
            raise ValueError("Invalid gravity reference, scale or joint speed")
        self.model = m = compile_model(config)
        self.data = mj.MjData(m)
        self.gravity = Gravity(config)
        self.reference, self.scale, self.speed = reference, scale, speed
        self.qid = [m.joint(n).qposadr[0] for n in ARM_NAMES]
        self.vid = [m.joint(n).dofadr[0] for n in ARM_NAMES]
        self.limits = np.array([m.joint(n).range for n in ARM_NAMES]).T
        self.tcp = [m.body(s + "_gripper_tcp").id for s in SIDES]
        self.kp = np.tile([80., 80., 80., 80., 40.], 2)
        # Euler integrates this derivative term implicitly, including on light wrists.
        self.kd = np.tile([5., 5., 3., 3., 1.5], 2)
        if tracking != "baseline":
            self.kp *= 2.0
            self.kd *= 1.7
        m.dof_damping[self.vid] = self.kd
        self.hold()
        self.opening = dict.fromkeys(grippers(config), 5.4)
        self.fingers = {}
        self.forward()

    @property
    def q(self):
        return self.data.qpos[self.qid]

    @property
    def dq(self):
        return self.data.qvel[self.vid]

    def sync_fingers(self):
        for name in self.gravity.sliders:
            j = self.model.joint(name)
            value = j.range[1] * (self.opening[name.split("_")[0]] / 5.4)
            self.fingers[name] = value
            self.data.qpos[j.qposadr] = value
            self.data.qvel[j.dofadr] = 0.

    def forward(self):
        self.sync_fingers()
        mj.mj_forward(self.model, self.data)

    def hold(self):
        self.goal = self.target = self.q
        self.velocity = np.zeros_like(self.target)
        self.remaining = 0
        self.period = 0.
        self.previous_motion = np.zeros(10, dtype=bool)
        self.feed_enabled = self.previous_motion.copy()

    def command(self, positions, period=1/60):
        """Receive one waypoint. Only interpolate from the current reference."""
        goal = np.asarray(positions, dtype=float)
        if goal.shape != self.target.shape or not np.isfinite(goal).all():
            raise ValueError("Expected ten finite joint positions")
        if not 0 <= period <= .05:
            raise ValueError("Invalid waypoint period")
        # A single step from rest has no reliable velocity observation.
        moving = np.repeat(np.max(np.abs(goal - self.goal).reshape(2, 5), axis=1) > 1e-6, 5)
        self.feed_enabled = (self.previous_motion & moving) | (period == 0.)
        self.previous_motion = moving
        self.goal = np.clip(goal, *self.limits)
        self.period = period if self.tracking != "baseline" else 0.
        self.remaining = round(self.period / self.model.opt.timestep)

    def advance_reference(self):
        dt = self.model.opt.timestep
        change = (np.clip(self.goal, *self.limits) - self.target) / max(1, self.remaining)
        self.remaining = max(0, self.remaining - 1)
        delta = np.clip(change, -self.speed * dt, self.speed * dt)
        self.target = self.target + delta
        if self.tracking == "baseline":
            return
        # First-order velocity filter (3 ms) with bounded slew on discontinuities.
        dv = (np.clip(delta / dt, -4., 4.) - self.velocity) * dt / (.003 + dt)
        self.velocity += np.clip(dv, -200 * dt, 200 * dt)

    def step(self):
        self.sync_fingers()
        q = self.q
        self.advance_reference()
        ref = q if self.reference == "actual" else self.target
        self.ff = self.scale * self.gravity.compute(ref, self.fingers)
        drive = self.kp * (self.target - q) + self.ff
        if self.tracking == "velocity":
            # Recover the interpolation and sampling delay. No future samples.
            lead = np.clip(self.velocity * (1.35 * self.period), -.02, .02)
            lead = np.clip(self.target + lead, *self.limits) - self.target
            drive += self.feed_enabled * (self.kd * self.velocity + self.kp * lead)
        damping = self.kd * self.dq
        self.data.qfrc_applied[self.vid] = np.clip(drive - damping, -25., 25.) + damping
        mj.mj_step(self.model, self.data)
        self.tau = self.data.qfrc_applied[self.vid] - self.kd * self.dq
