"""MuJoCo stand-in for the robot side of /lowstate and /arm_sdk.

It lets the real hardware controller binary run without a robot. Refuses to start
outside a private localhost-only ROS domain. The robot's own arm controller is
modelled as gravity-compensated PD at the pose measured on the real G1.

python3 -m g1_mujoco_sim.fake_robot [--model left] [--payload 1.0] [--friction 0.8] [--viewer]
"""
import argparse
import os
import time

if os.getenv("DISPLAY"):
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_go.msg import MotorCmds, MotorState, MotorStates
from unitree_hg.msg import LowCmd, LowState

from .twin import REAL_FRICTION, REST, STICTION_RATIO, ArmPlant

MOTORS = [15, 16, 17, 18, 19, 22, 23, 24, 25, 26]
WEIGHT = 29


def require_isolation():
    if (os.getenv("ROS_LOCALHOST_ONLY") != "1" or not 90 <= int(os.getenv("ROS_DOMAIN_ID", "0")) <= 99
            or "CYCLONEDDS_URI" in os.environ):
        raise RuntimeError("Fake robot needs ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID 90-99 and no CYCLONEDDS_URI")


class FakeRobot(Node):
    def __init__(self, model="left", payload_scale=1., friction=.3, viewer=False, roll_stop=None, stiction=1.):
        require_isolation()
        super().__init__("g1_fake_robot")
        self.plant = ArmPlant(model, payload_scale, friction, roll_stop=roll_stop, stiction=stiction)
        self.sim = self.plant.sim
        self.kp, self.kd = np.zeros(10), np.zeros(10)
        self.q_cmd, self.dq_cmd, self.tau_cmd = REST.copy(), np.zeros(10), np.zeros(10)
        self.weight = 0.
        self.commands = self.sport_requests = self.gripper_commands = 0
        self.state = LowState()
        self.pub = self.create_publisher(LowState, "/lowstate", 10)
        self.create_subscription(LowCmd, "/arm_sdk", self.on_cmd, 10)
        from unitree_api.msg import Request
        self.create_subscription(Request, "/api/sport/request", self.on_sport, 10)
        self.finger = {}
        for side in self.sim.opening:
            self.finger[side] = self.create_publisher(MotorStates, f"/dex1/{side}/state", 1)
            self.create_subscription(MotorCmds, f"/dex1/{side}/cmd",
                                     lambda msg, side=side: self.on_grip(side, msg),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.viewer = None
        if viewer:
            from mujoco.viewer import launch_passive
            self.viewer = launch_passive(self.sim.model, self.sim.data)
            with self.viewer.lock():
                self.viewer.opt.geomgroup[0] = 0
                self.viewer.cam.lookat[:] = [.15, 0., .12]
                self.viewer.cam.azimuth, self.viewer.cam.distance = 140., 1.75
                self.viewer.cam.elevation = -15.
        self.last = time.monotonic()
        self.count = 0
        self.create_timer(.004, self.tick)

    def on_cmd(self, msg):
        self.commands += 1
        self.weight = float(np.clip(msg.motor_cmd[WEIGHT].q, 0., 1.))
        for i, k in enumerate(MOTORS):
            c = msg.motor_cmd[k]
            self.q_cmd[i], self.dq_cmd[i] = c.q, c.dq
            self.kp[i], self.kd[i], self.tau_cmd[i] = c.kp, c.kd, c.tau

    def on_sport(self, _):
        self.sport_requests += 1

    def on_grip(self, side, msg):
        self.gripper_commands += 1
        if len(msg.cmds) == 1 and np.isfinite(msg.cmds[0].q):
            self.sim.opening[side] = float(np.clip(msg.cmds[0].q, 0., 5.4))

    def tick(self):
        now = time.monotonic()
        steps = int((now - self.last) / .001)
        self.last += steps * .001
        for _ in range(min(steps, 40)):
            self.plant.step(self.q_cmd, self.kp, self.kd, self.tau_cmd, self.dq_cmd, self.weight)
        q, dq = self.sim.q, self.sim.dq
        for i, k in enumerate(MOTORS):
            m = self.state.motor_state[k]
            m.q, m.dq, m.tau_est = float(q[i]), float(dq[i]), float(self.plant.tau[i])
        self.pub.publish(self.state)
        self.count += 1
        if self.count % 5 == 0:
            for side, pub in self.finger.items():
                pub.publish(MotorStates(states=[MotorState(q=float(self.sim.opening[side]))]))
        if self.viewer and self.count % 8 == 0 and self.viewer.is_running():
            self.sim.forward()
            self.viewer.sync()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="left")
    parser.add_argument("--payload", type=float, default=1.0)
    parser.add_argument("--friction", type=float, help="Nm for every joint. Default: as fitted on the real robot")
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    if args.friction is None:
        node = FakeRobot(args.model, args.payload, REAL_FRICTION, args.viewer, stiction=STICTION_RATIO)
    else:
        node = FakeRobot(args.model, args.payload, args.friction, args.viewer)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.viewer:
            node.viewer.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
