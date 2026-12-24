"""Read-only recorder for hardware runs. Writes robot.csv at about 100 Hz.

Columns per joint: measured q, dq, estimated torque, temperature, then the arm_sdk
position target, gains and feedforward torque. Creates no publisher.
"""
import csv
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_go.msg import MotorStates
from g1_control_msgs.msg import ArmCommandDebug
from unitree_hg.msg import LowState

from g1_changer_description import COMMAND_NAMES

MOTORS = [15, 16, 17, 18, 19, 22, 23, 24, 25, 26, 12]
NAMES = [*COMMAND_NAMES, "waist_yaw"]


class Recorder(Node):
    def __init__(self, path):
        super().__init__("g1_quest_recorder", enable_rosout=False, start_parameter_services=False)
        self.file = open(path, "x", newline="")
        self.writer = csv.writer(self.file, lineterminator="\n")
        self.writer.writerow(["stamp", "roll", "pitch", "yaw", "weight", "cmd_age", "gripper"] + [
            f"{n}.{k}" for n in NAMES for k in ("q", "dq", "tau", "temp", "cmd_q", "kp", "kd", "cmd_tau")])
        self.command, self.command_at, self.gripper, self.last = None, 0., "", 0.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Do not subscribe to /arm_sdk. A second reader can switch DDS to multicast. In the one
        # run that did this, the motors ignored new commands for up to 0.7 s.
        self.create_subscription(ArmCommandDebug, "/g1/debug/arm_command", self.on_command, qos)
        self.create_subscription(MotorStates, "/dex1/left/state", self.on_gripper, qos)
        self.create_subscription(LowState, "/lowstate", self.on_state, qos)

    def on_command(self, msg):
        self.command, self.command_at = msg, time.time()

    def on_gripper(self, msg):
        if msg.states:
            self.gripper = round(msg.states[0].q, 4)

    def on_state(self, msg):
        now = time.time()
        if now - self.last < .0095:
            return
        self.last = now
        c = self.command
        row = [f"{now:.4f}", *(f"{x:.4f}" for x in msg.imu_state.rpy),
               "" if c is None else round(c.weight, 3),
               "" if c is None else f"{now - self.command_at:.3f}", self.gripper]
        for i, name in zip(MOTORS, NAMES):
            m = msg.motor_state[i]
            row += [f"{m.q:.5f}", f"{m.dq:.4f}", f"{m.tau_est:.4f}", int(m.temperature[0])]
            if c is None or name not in c.joint_names:
                row += ["", "", "", ""]
            else:
                k = c.joint_names.index(name)
                row += [f"{c.commanded_positions[k]:.5f}", f"{c.kp[k]:.1f}", f"{c.kd[k]:.2f}",
                        f"{c.feedforward_torques[k]:.4f}"]
        self.writer.writerow(row)


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl+C can interrupt a message conversion. Rows already written are kept.
        if rclpy.ok():
            raise
    finally:
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
