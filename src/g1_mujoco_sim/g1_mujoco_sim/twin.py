"""Offline twin of the hardware arm path: servo law, motor PD, gravity and friction.

ServoLaw mirrors ArmSdkController in g1_control_interface. Keep both in step.
"""
import mujoco as mj
import numpy as np

from g1_changer_description.arms import Gravity
from .core import ArmSimulation

REST = np.array([.291, .224, -.02, .982, .085, .296, -.235, .02, .978, -.065])
PERIOD = .02
TORQUE_RATE = 40.
TORQUE_LIMIT = 10.
TORQUE_TIMEOUT = .15
# Fitted from the slow and normal hardware runs of 2026-12-25, in Nm.
REAL_FRICTION = np.array([.62, .30, .17, .53, .21, .35, .28, .18, .40, .23])
STICTION_RATIO = 1.6        # Breakaway over sliding friction. Assumed, not measured
STRIBECK_RPS = .05


class ArmPlant:
    """MuJoCo arms driven by motor commands. payload scales gravity load only."""

    def __init__(self, model="left", payload=1., friction=.3, start=REST, roll_stop=None, stiction=1.):
        self.sim = sim = ArmSimulation(model)
        # Reflected rotor inertia, as in Unitree MJCF files. The URDF omits it.
        sim.model.dof_armature[sim.vid] = .01
        self.damping = .1
        sim.model.dof_damping[sim.vid] = self.damping
        self.friction, self.stiction = np.broadcast_to(friction, 10).astype(float), float(stiction)
        sim.model.dof_frictionloss[sim.vid] = self.friction
        if roll_stop is not None:
            # Stand-in for the upper arm touching the torso.
            joint = sim.model.joint("left_shoulder_roll_joint").id
            sim.model.jnt_range[joint, 0] = roll_stop
        sim.data.qpos[sim.qid] = start
        sim.forward()
        self.payload = payload
        self.gravity = Gravity(model)
        self.tau = np.zeros(10)

    @property
    def q(self):
        return self.sim.q

    @property
    def dq(self):
        return self.sim.dq

    def step(self, q_cmd, kp, kd, tau_cmd, dq_cmd=0., weight=1.):
        sim = self.sim
        sim.sync_fingers()
        q, dq = sim.q, sim.dq
        load = self.gravity.compute(q, sim.fingers)
        own = 60. * (REST - q) - 1.5 * dq + load
        sdk = kp * (q_cmd - q) + kd * (dq_cmd - dq) + tau_cmd
        self.tau = np.clip(weight * sdk + (1 - weight) * own, -25., 25.)
        # Integrate the velocity gain implicitly. Light wrists diverge otherwise.
        gain = weight * np.asarray(kd) + (1 - weight) * 1.5
        sim.model.dof_damping[sim.vid] = self.damping + gain
        if self.stiction != 1.:
            sim.model.dof_frictionloss[sim.vid] = self.friction * (
                1. + (self.stiction - 1.) * np.exp(-(dq / STRIBECK_RPS)**2))
        sim.data.qfrc_applied[sim.vid] = self.tau + gain * dq - (self.payload - 1.) * load
        mj.mj_step(sim.model, sim.data)


class ServoLaw:
    def __init__(self, q, speed=.5, window=.05, kp=60., kd=1.5, velocity_feedforward=False,
                 friction=0., friction_scale=1., friction_speed=.08, friction_error=.02, friction_filter=.3):
        """friction: sliding friction per joint in Nm. The push follows the commanded motion
        and the remaining error, so it fades to zero at rest."""
        self.target, self.commanded = np.array(q, float), np.array(q, float)
        self.speed, self.window, self.kp, self.kd = speed, window, kp, kd
        self.use_velocity = velocity_feedforward
        self.torque_target, self.torque = np.zeros(10), np.zeros(10)
        self.velocity = np.zeros(10)
        self.at = -1.
        self.friction = friction_scale * np.broadcast_to(friction, 10)
        self.friction_speed, self.friction_error, self.friction_filter = friction_speed, friction_error, friction_filter
        self.slow_velocity, self.measured = np.zeros(10), np.array(q, float)

    def stream(self, positions, measured, torque, now):
        self.measured = np.array(measured, float)
        self.target = measured + np.clip(positions - measured, -self.window, self.window)
        self.torque_target = np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT)
        self.at = now

    def tick(self, now):
        goal = self.torque_target if now - self.at < TORQUE_TIMEOUT else np.zeros(10)
        limit = TORQUE_RATE * PERIOD
        self.torque = self.torque + np.clip(goal - self.torque, -limit, limit)
        step = self.speed * PERIOD
        move = np.clip(self.target - self.commanded, -step, step)
        self.commanded = self.commanded + move
        self.velocity = move / PERIOD if self.use_velocity else np.zeros(10)
        self.slow_velocity = self.slow_velocity + self.friction_filter * (move / PERIOD - self.slow_velocity)
        push = np.zeros(10)
        if self.friction.any() and now - self.at < TORQUE_TIMEOUT:
            push = self.friction * np.tanh(self.slow_velocity / self.friction_speed
                                           + (self.commanded - self.measured) / self.friction_error)
        return self.commanded, self.kp, self.kd, self.torque + push, self.velocity
