"""ROS 2 transport for the isolated fixed-base simulator."""
from functools import partial
import math
import os
import time

# Select XWayland on desktops with an X display before MuJoCo imports GLFW.
if os.getenv("DISPLAY"):
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from g1_control_msgs.msg import ArmJointCommand, ArmJointState, ControllerStatus
from unitree_go.msg import MotorCmds, MotorState, MotorStates
from g1_changer_description import COMMAND_NAMES

from .core import ArmSimulation


class Simulator(Node):
    def __init__(self):
        super().__init__("g1_mujoco_sim")
        config = self.declare_parameter("urdf_model", "both").value
        reference = self.declare_parameter("gravity_reference", "actual").value
        scale = self.declare_parameter("gravity_scale", 1.).value
        enabled = self.declare_parameter("gravity_compensation", True).value
        speed = self.declare_parameter("sim_joint_speed", 4.).value
        tracking = self.declare_parameter("sim_tracking", "velocity").value
        self.sim = ArmSimulation(config, reference, scale if enabled else 0., speed, tracking)
        self.viewer = None
        if self.declare_parameter("sim_viewer", True).value:
            from mujoco.viewer import launch_passive
            self.viewer = launch_passive(self.sim.model, self.sim.data)
            with self.viewer.lock():
                self.viewer.opt.geomgroup[0] = 0
                self.viewer.cam.lookat[:] = [.15, 0., .12]
                self.viewer.cam.azimuth = 140.
                self.viewer.cam.distance = 1.75
                self.viewer.cam.elevation = -15.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(ArmJointCommand, "/g1_sim/g1/command/arm_joints", self.command, qos)
        self.arm_pub = self.create_publisher(ArmJointState, "/g1_sim/g1/state/arm", 1)
        self.status_pub = self.create_publisher(ControllerStatus, "/g1_sim/g1/state/controller_status", 1)
        self.finger_pub = {}
        for side in self.sim.opening:
            topic = "/g1_sim/dex1/" + side
            self.create_subscription(MotorCmds, topic + "/cmd", partial(self.grip, side), qos)
            self.finger_pub[side] = self.create_publisher(MotorStates, topic + "/state", qos)
        self.last_command = None
        self.count = 0
        self.last_step = time.monotonic()
        self.create_timer(.004, self.tick)
        self.get_logger().info(f"MuJoCo {config}, gravity={reference if enabled else 'off'}, "
                               f"tracking={tracking}, speed={speed} rad/s, fixed base, free space")

    def command(self, msg):
        if (msg.is_delta or tuple(msg.joint_names) != COMMAND_NAMES or
                len(msg.positions) != 10 or not np.isfinite(msg.positions).all()):
            return
        self.sim.command(msg.positions)
        self.last_command = time.monotonic()

    def grip(self, side, msg):
        if len(msg.cmds) == 1 and math.isfinite(msg.cmds[0].q):
            self.sim.opening[side] = np.clip(msg.cmds[0].q, 0., 5.4)

    def tick(self):
        sim = self.sim
        if self.last_command is not None and time.monotonic() - self.last_command > .25:
            sim.hold()
            self.last_command = None
        # Recover small viewer/ROS timing stalls without replaying a long pause.
        now = time.monotonic()
        steps = int((now - self.last_step) / sim.model.opt.timestep)
        self.last_step += steps * sim.model.opt.timestep
        for _ in range(min(steps, 30)):
            sim.step()
        self.count += 1
        if self.count % 3 == 0:
            stamp = self.get_clock().now().to_msg()
            arm = ArmJointState(joint_names=list(COMMAND_NAMES), has_state=True,
                                positions=sim.q.tolist(), velocities=sim.dq.tolist())
            arm.header.stamp = stamp
            self.arm_pub.publish(arm)
            for side, pub in self.finger_pub.items():
                pub.publish(MotorStates(states=[MotorState(q=float(sim.opening[side]))]))
        if self.count % 25 == 0:
            status = ControllerStatus(lowstate_online=True, arm_control_active=True,
                                      arm_model="G1ARM5", message="MuJoCo")
            status.header.stamp = self.get_clock().now().to_msg()
            self.status_pub.publish(status)
        if self.viewer and self.count % 8 == 0:
            if not self.viewer.is_running():
                rclpy.try_shutdown()
                return
            sim.forward()
            self.viewer.sync()

    def destroy_node(self):
        if self.viewer:
            self.viewer.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
