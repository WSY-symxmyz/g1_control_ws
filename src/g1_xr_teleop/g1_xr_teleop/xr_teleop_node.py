import math
import os
from g1_changer_description import COMMAND_NAMES, grippers
import time
from functools import partial
import traceback

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from g1_control_msgs.msg import (
    ArmJointCommand,
    ArmJointState,
    ControllerStatus as ControllerStatusMsg,
    LocoCommand,
)

from unitree_go.msg import MotorCmd, MotorCmds, MotorStates

from .gripper_control import GripperControl, requested_openings
from .arm_command_mapper import ArmCommandMapper
from .approach_limit import ApproachLimit
from .arm_hold_state import ArmHoldState
from .arm_ik_adapter import ArmIKAdapter
from .calibration import CalibrationState
from .pose_source import make_input, resolve_pose_frame, resolve_tracking_mode
from .loco_command_mapper import LocoCommandMapper
from .safety_gate import SafetyGate, controller_stream_is_fresh
from .teleop_types import ArmState, ControllerStatus
from .stall_guard import StallGuard
from .workspace import BOXES, Workspace
from .xr_input_adapter import XRInputAdapter


class G1XRTeleopNode(Node):
    def __init__(self):
        super().__init__("g1_xr_teleop_node")
        self._declare_parameters()

        if "dry_run" in self._parameter_overrides:
            raise ValueError("dry_run was removed. Use simulation:=true for MuJoCo")
        self.simulation = self.get_parameter("simulation").value
        if type(self.simulation) is not bool:
            raise ValueError("simulation must be boolean")
        prefix = "/g1_sim" if self.simulation else ""
        self.urdf_model = self.get_parameter("urdf_model").value
        self.tool_sides = grippers(self.urdf_model)
        self.feedback_at = self.status_at = -math.inf
        self.gravity = None
        self.grippers = {}
        self.enable_arm = self.get_parameter("enable_arm").value
        self.enable_loco = not self.simulation and self.get_parameter("enable_loco").value
        self.print_debug = self.get_parameter("print_debug").value
        self.arm_model = self.get_parameter("arm_model").value
        self.arm_joint_names = self._arm_joint_names()

        if self.simulation and self.arm_model != "G1ARM5":
            raise ValueError("The six simulation models require G1ARM5")
        self.gravity_reference = self.get_parameter("gravity_reference").value
        self.gravity_scale = self.get_parameter("gravity_scale").value
        if self.gravity_reference not in ("actual", "target") or not 0 <= self.gravity_scale <= 1:
            raise ValueError("Invalid gravity reference or scale")
        if not self.simulation and self.get_parameter("gravity_compensation").value:
            from g1_changer_description.arms import Gravity
            if self.arm_model != "G1ARM5" or tuple(self.arm_joint_names) != COMMAND_NAMES:
                raise ValueError("Gravity requires standard G1ARM5 order")
            self.gravity = Gravity(self.urdf_model)

        arm_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.arm_command_pub = self.create_publisher(
            ArmJointCommand, prefix + "/g1/command/arm_joints", arm_qos
        )
        self.loco_command_pub = (
            self.create_publisher(LocoCommand, "/g1/command/loco", 10)
            if self.enable_loco else None
        )
        self.arm_state_sub = self.create_subscription(
            ArmJointState,
            prefix + "/g1/state/arm",
            self._on_arm_state,
            10,
        )
        self.status_sub = self.create_subscription(
            ControllerStatusMsg,
            prefix + "/g1/state/controller_status",
            self._on_status,
            10,
        )

        self.arm_state = ArmState()
        self.status = ControllerStatus()
        self.last_safety_reason_keys = []
        self.last_safe = False
        self.last_loco_allowed = self.enable_loco
        self.last_right_a_pressed = False
        self.debug_tick_count = 0
        self.xr_stuck_timeout_sec = float(self.get_parameter("xr_stuck_timeout_sec").value)
        self.xr_controller_command_timeout_sec = float(
            self.get_parameter("xr_controller_command_timeout_sec").value
        )
        if self.xr_controller_command_timeout_sec <= 0.0:
            raise ValueError("xr_controller_command_timeout_sec must be positive")
        self.xr_event_counts = {
            "camera_events": None,
            "controller_events": None,
            "hand_events": None,
        }
        self.xr_event_times = {
            "camera_events": None,
            "controller_events": None,
            "hand_events": None,
        }
        self.xr_value_signatures = {
            "head_pose": None,
            "controller": None,
        }
        self.xr_value_times = {
            "head_pose": None,
            "controller": None,
        }
        self.xr_health = {
            "stuck": False,
            "camera_stale": False,
            "controller_stale": False,
            "hand_stale": False,
            "head_pose_stale": False,
            "controller_value_stale": False,
            "controller_command_fresh": False,
            "camera_delta": 0,
            "controller_delta": 0,
            "hand_delta": 0,
            "camera_age_sec": None,
            "controller_age_sec": None,
            "hand_age_sec": None,
            "head_pose_change_age_sec": None,
            "controller_value_change_age_sec": None,
        }

        backend = self.get_parameter("xr_backend").value
        mode = resolve_tracking_mode(self.get_parameter("arm_tracking_mode").value, backend)
        self.pose_frame = resolve_pose_frame(
            self.get_parameter("pose_frame").value, backend, mode)
        takeover = None
        if mode == "absolute":
            takeover = dict(max_distance_m=self.get_parameter("takeover_max_distance_m").value,
                            speed_mps=self.get_parameter("takeover_speed_mps").value,
                            turn_rps=self.get_parameter("takeover_turn_rps").value,
                            min_sec=self.get_parameter("takeover_min_sec").value)
            if self.simulation:
                # Straight-line approach without collision checks. Simulation only.
                takeover.update(far_distance_m=self.get_parameter("takeover_far_distance_m").value,
                                far_speed_mps=self.get_parameter("takeover_far_speed_mps").value)
            if min(takeover.values()) <= 0:
                raise ValueError("Takeover limits must be positive")
        self.calibration = CalibrationState(
            mode,
            self.get_parameter("arm_position_scale").value,
            self.get_parameter("arm_rotation_scale").value,
            takeover,
        )
        self.arm_mapper = ArmCommandMapper(
            self.arm_joint_names,
            self.get_parameter("arm_command_duration_sec").value,
        )
        self.takeover_message = ""
        self.unreachable_since = None
        self.stop_hold = None
        self.engaged_once = self.feedback_lost = False
        self.ik_reference = self.get_parameter("ik_reference").value
        if self.ik_reference not in ("measured", "command"):
            raise ValueError("ik_reference must be measured or command")
        self.last_arm_target = None
        self.stall = StallGuard() if self.get_parameter("stall_guard").value else None
        self.clearance = None
        if self.get_parameter("clearance_limit_m").value > 0.:
            from .clearance import ClearanceGuard
            self.clearance = ClearanceGuard(
                self.urdf_model, self.get_parameter("clearance_limit_m").value,
                1.0 / self.get_parameter("control_rate_hz").value,
                self.get_parameter("clearance_brake_sec").value)
        self.workspace = (Workspace(*BOXES[self.get_parameter("workspace_box").value])
                          if self.get_parameter("workspace_limit").value else None)
        self.approach_limit = ApproachLimit(self.get_parameter("takeover_joint_rps").value)
        self.arm_hold = ArmHoldState(len(self.arm_joint_names))
        self.loco_mapper = LocoCommandMapper(
            self.get_parameter("loco_max_vx").value,
            self.get_parameter("loco_max_vy").value,
            self.get_parameter("loco_max_omega").value,
            self.get_parameter("loco_deadzone").value,
            self.get_parameter("loco_command_duration_sec").value,
            self.get_parameter("loco_continuous").value,
        )
        self.safety_gate = SafetyGate(
            self.get_parameter("require_deadman").value,
            self.get_parameter("squeeze_threshold").value,
            self.get_parameter("max_abs_joint_step_rad").value,
        )

        self._check_xr_backend()
        self.arm_ik = self._make_arm_ik()
        self.xr_input = self._make_xr_input()

        period = 1.0 / float(self.get_parameter("control_rate_hz").value)
        if self.get_parameter("enable_gripper").value:
            self.grippers = {side: GripperControl() for side in self.tool_sides}
            self.gripper_publishers = {}
            self.gripper_debug_time = 0.0
            for side in self.grippers:
                self.create_subscription(MotorStates, f"{prefix}/dex1/{side}/state",
                                         partial(self._gripper_feedback, side), arm_qos)
                self.gripper_publishers[side] = self.create_publisher(
                        MotorCmds, f"{prefix}/dex1/{side}/cmd", arm_qos)
            self.gripper_timer = self.create_timer(period, self._gripper_tick)
        self.record = None
        path = os.getenv("G1_SIM_SESSION" if self.simulation else "G1_ROBOT_SESSION")
        if path and self.arm_model == "G1ARM5":
            from .session_log import SessionLog
            self.record = SessionLog(path, self.urdf_model, mode=self.calibration.mode,
                                     simulation=self.simulation,
                                     pose_frame=self.pose_frame,
                                     backend=self.get_parameter("xr_backend").value)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info(
            "g1_xr_teleop started "
            f"(simulation={self.simulation}, urdf={self.urdf_model}, enable_xr={self.get_parameter('enable_xr').value}, "
            f"enable_ik={self.get_parameter('enable_ik').value}, arm_model={self.arm_model}, "
            f"arm_tracking_mode={self.calibration.mode}, pose_frame={self.pose_frame})"
        )

    def destroy_node(self):
        try:
            self.xr_input.close()
        except Exception:
            self.get_logger().warn("Failed to close XR input adapter")
        if self.record:
            self.record.close()
        super().destroy_node()

    def _declare_parameters(self):
        self.declare_parameter("simulation", True)
        self.declare_parameter("xr_backend", "webxr")
        self.declare_parameter("xr_transport", "usb")
        self.declare_parameter("quest_serial", "")
        self.declare_parameter("udp_port", 47110)
        self.declare_parameter("allow_hardware_quest", False)
        self.declare_parameter("workspace_limit", False)
        self.declare_parameter("workspace_box", "none")
        self.declare_parameter("clearance_limit_m", 0.0)
        self.declare_parameter("headset_wear", "head")
        self.declare_parameter("clearance_brake_sec", 0.25)
        self.declare_parameter("ik_reference", "measured")
        self.declare_parameter("stall_guard", False)
        self.declare_parameter("ik_min_abduction_rad", -10.0)
        self.declare_parameter("ik_joint_lower", [-10.0] * 10)
        self.declare_parameter("ik_joint_upper", [10.0] * 10)
        self.declare_parameter("ik_restart_after", 0)
        self.declare_parameter("pose_frame", "auto")
        self.declare_parameter("takeover_max_distance_m", 0.30)
        self.declare_parameter("takeover_speed_mps", 0.25)
        self.declare_parameter("takeover_far_distance_m", 1.2)
        self.declare_parameter("takeover_far_speed_mps", 0.15)
        self.declare_parameter("takeover_joint_rps", 0.6)
        self.declare_parameter("takeover_turn_rps", 1.0)
        self.declare_parameter("takeover_min_sec", 0.6)
        self.declare_parameter("urdf_model", "both")
        self.declare_parameter("gravity_compensation", False)
        self.declare_parameter("gravity_reference", "actual")
        self.declare_parameter("gravity_scale", 1.0)
        self.declare_parameter("control_rate_hz", 30.0)
        self.declare_parameter("input_mode", "controller")
        self.declare_parameter("display_mode", "pass-through")
        self.declare_parameter("arm_model", "G1ARM5")
        self.declare_parameter("img_server_ip", "192.168.123.164")
        self.declare_parameter("enable_xr", False)
        self.declare_parameter("enable_ik", False)
        self.declare_parameter("ik_backend", "native_optimization")
        self.declare_parameter("ik_position_weight", 50.0)
        self.declare_parameter("ik_rotation_weight", 0.0)
        self.declare_parameter("ik_regularization_weight", 0.02)
        self.declare_parameter("ik_smooth_weight", 0.1)
        self.declare_parameter("ik_max_nfev", 30)
        self.declare_parameter("ik_ftol", 1e-4)
        self.declare_parameter("ik_xtol", 1e-4)
        self.declare_parameter("ik_gtol", 1e-4)
        self.declare_parameter("ik_max_output_step_rad", 0.10)
        self.declare_parameter("ik_max_position_error_m", 0.30)
        self.declare_parameter("ik_max_rotation_error_rad", 2.0)
        self.declare_parameter("ik_filter_weights", [0.4, 0.3, 0.2, 0.1])
        self.declare_parameter("arm_tracking_mode", "relative")
        self.declare_parameter("arm_position_scale", 1.0)
        self.declare_parameter("arm_rotation_scale", 1.0)
        self.declare_parameter("enable_gripper", False)
        self.declare_parameter("enable_arm", True)
        self.declare_parameter("enable_loco", True)
        self.declare_parameter("require_deadman", True)
        self.declare_parameter("squeeze_threshold", 0.2)
        self.declare_parameter("max_abs_joint_step_rad", 0.2)
        self.declare_parameter("arm_command_duration_sec", 0.05)
        self.declare_parameter("loco_command_duration_sec", 0.15)
        self.declare_parameter("loco_continuous", True)
        self.declare_parameter("loco_max_vx", 0.2)
        self.declare_parameter("loco_max_vy", 0.1)
        self.declare_parameter("loco_max_omega", 0.25)
        self.declare_parameter("loco_deadzone", 0.08)
        self.declare_parameter("print_debug", False)
        self.declare_parameter("xr_controller_command_timeout_sec", 0.25)
        self.declare_parameter("xr_stuck_timeout_sec", 1.0)
        self.declare_parameter(
            "g1arm7_joint_names",
            [
                "left_shoulder_pitch",
                "left_shoulder_roll",
                "left_shoulder_yaw",
                "left_elbow",
                "left_wrist_roll",
                "left_wrist_pitch",
                "left_wrist_yaw",
                "right_shoulder_pitch",
                "right_shoulder_roll",
                "right_shoulder_yaw",
                "right_elbow",
                "right_wrist_roll",
                "right_wrist_pitch",
                "right_wrist_yaw",
            ],
        )
        self.declare_parameter(
            "g1arm5_joint_names",
            [
                "left_shoulder_pitch",
                "left_shoulder_roll",
                "left_shoulder_yaw",
                "left_elbow_pitch",
                "left_elbow_roll",
                "right_shoulder_pitch",
                "right_shoulder_roll",
                "right_shoulder_yaw",
                "right_elbow_pitch",
                "right_elbow_roll",
            ],
        )

    def _check_xr_backend(self):
        backend = self.get_parameter("xr_backend").value
        if backend not in ("native", "passthrough", "webxr", "udp"):
            raise ValueError("Unknown XR backend")
        if backend != "webxr" and self.get_parameter("input_mode").value != "controller":
            raise ValueError("Native Quest is limited to simulated controller input")
        if backend != "webxr" and not self.simulation:
            # Only scripts/quest_robot.sh sets this, after an operator confirmation.
            if backend != "udp" or self.get_parameter("allow_hardware_quest").value is not True:
                raise ValueError("Native Quest is limited to simulated controller input")
            if (self.get_parameter("enable_loco").value or self.gravity is None
                    or not self.get_parameter("require_deadman").value
                    or self.clearance is None
                    or self.calibration.mode != "absolute"):
                raise ValueError("Hardware UDP needs absolute mode, gravity, deadman and no locomotion")
        return backend

    def _make_xr_input(self):
        backend = G1XRTeleopNode._check_xr_backend(self)
        if self.get_parameter("enable_xr").value and (
                backend == "udp" or self.pose_frame == "world"):
            return make_input(self, backend)
        if backend in ("native", "passthrough"):
            if self.get_parameter("enable_xr").value:
                from .native_input import NativeInput
                self.get_logger().info("Native Quest: head-relative poses, release both grips to arm")
                return NativeInput(self.get_parameter("xr_transport").value,
                                   self.get_parameter("quest_serial").value,
                                   self.xr_controller_command_timeout_sec, backend)
        return XRInputAdapter(
            self.get_parameter("enable_xr").value,
            self.get_parameter("input_mode").value,
            self.get_parameter("display_mode").value,
            self.get_parameter("img_server_ip").value,
            self.get_logger(),
        )

    def _make_arm_ik(self):
        return ArmIKAdapter(
            self.get_parameter("enable_ik").value,
            self.arm_model,
            self.get_logger(),
            self.get_parameter("ik_backend").value,
            {
                "urdf_model": self.urdf_model,
                "position_weight": self.get_parameter("ik_position_weight").value,
                "rotation_weight": self._rotation_weight(),
                "restart_after": self.get_parameter("ik_restart_after").value,
                "min_abduction_rad": self.get_parameter("ik_min_abduction_rad").value,
                **({key: list(self.get_parameter("ik_" + key).value) for key in ("joint_lower", "joint_upper")}
                   if self.arm_model == "G1ARM5" else {}),
                "regularization_weight": self.get_parameter(
                    "ik_regularization_weight"
                ).value,
                "smooth_weight": self.get_parameter("ik_smooth_weight").value,
                "max_nfev": self.get_parameter("ik_max_nfev").value,
                "ftol": self.get_parameter("ik_ftol").value,
                "xtol": self.get_parameter("ik_xtol").value,
                "gtol": self.get_parameter("ik_gtol").value,
                "max_output_step_rad": self.get_parameter(
                    "ik_max_output_step_rad"
                ).value,
                "max_acceptable_position_error_m": self.get_parameter(
                    "ik_max_position_error_m"
                ).value,
                "max_acceptable_rotation_error_rad": self.get_parameter(
                    "ik_max_rotation_error_rad"
                ).value,
                "filter_weights": self.get_parameter("ik_filter_weights").value,
            },
        )

    def _rotation_weight(self):
        """Position first in simulation. Five joints cannot meet a full pose."""
        value = self.get_parameter("ik_rotation_weight").value
        if value == 0. and self.simulation:
            return 0.1
        return value

    def _arm_joint_names(self):
        if self.arm_model == "G1ARM5":
            return list(self.get_parameter("g1arm5_joint_names").value)
        return list(self.get_parameter("g1arm7_joint_names").value)

    def _on_arm_state(self, msg):
        self.feedback_at = time.monotonic()
        self.arm_state = ArmState(
            joint_names=list(msg.joint_names),
            positions=list(msg.positions),
            velocities=list(msg.velocities),
            has_state=bool(msg.has_state),
        )

        if self.record and msg.has_state:
            stamp = msg.header.stamp
            self.record.write(state=stamp.sec + stamp.nanosec*1e-9,
                              q=self._current_positions_for_ik())

    def _on_status(self, msg):
        self.status_at = time.monotonic()
        self.status = ControllerStatus(
            lowstate_online=bool(msg.lowstate_online),
            arm_control_active=bool(msg.arm_control_active),
            loco_control_active=bool(msg.loco_control_active),
            fsm_id=int(msg.fsm_id),
            fsm_mode=int(msg.fsm_mode),
            arm_model=str(msg.arm_model),
            message=str(msg.message),
        )

    def _gripper_feedback(self, side, msg):
        position = msg.states[0].q if len(msg.states) == 1 else math.nan
        self.grippers[side].feedback(position, time.monotonic())

    def _gripper_tick(self):
        sample = self.xr_input.gripper_sample()
        now = time.monotonic()
        openings = requested_openings(sample, now, self.xr_controller_command_timeout_sec,
                                     self.safety_gate.squeeze_threshold)
        debug = self.print_debug and now - self.gripper_debug_time >= 1.0
        for side, opening in zip(("left", "right"), openings):
            if side not in self.grippers:
                continue
            control = self.grippers[side]
            command = control.step(now, opening)
            if command is not None:
                motor = MotorCmd(mode=1, q=command, kp=5.0, kd=0.05)
                self.gripper_publishers[side].publish(MotorCmds(cmds=[motor]))
            if debug:
                self.get_logger().info(
                    f"gripper {side}: opening={opening} measured={control.position} "
                    f"desired={control.desired} command={command}")
        if debug:
            self.gripper_debug_time = now

    def _on_timer(self):
        try:
            self._tick()
        except Exception:
            self.get_logger().error(traceback.format_exc())

    def _tick(self):
        now = time.monotonic()
        if now - self.feedback_at > .25:
            self.arm_state.has_state = False
        if now - self.status_at > .5:
            self.status.lowstate_online = False
        if self.engaged_once and not (self.arm_state.has_state and self.status.lowstate_online):
            # The robot moved unseen. Do not resume on a held grip.
            if not self.feedback_lost:
                self.get_logger().error("Robot feedback lost. Release both grips to continue")
                self._notify("stop", (True, True))
            self.feedback_lost = True
            self.safety_gate.require_release()
        else:
            self.feedback_lost = False
        frame = self.xr_input.get_frame()
        stamp = self.get_clock().now().to_msg()
        xr_debug = self.xr_input.debug_snapshot()
        xr_health = self._update_xr_health(frame, xr_debug)

        left_wrist = right_wrist = None
        target_positions = None
        measured_pose_error = None
        current_positions = self._current_positions_for_ik()
        current_velocities = self._current_velocities_for_ik()
        controller_stream_healthy = bool(
            xr_health.get("controller_command_fresh", False)
        )
        left_enabled, right_enabled = self.safety_gate.controller_enables(
            frame.controller,
            stream_healthy=controller_stream_healthy,
        )
        any_controller_enabled = left_enabled or right_enabled
        arm_hold_reference = current_positions

        if self.enable_arm and self.get_parameter("enable_ik").value:
            left_robot_pose, right_robot_pose = self.arm_ik.forward_kinematics(
                current_positions
            )
            xr_poses = [frame.left_wrist_pose, frame.right_wrist_pose]
            if self.workspace is not None and self.calibration.mode == "absolute":
                xr_poses = self.workspace.clamp(xr_poses)
                if self.workspace.message and any_controller_enabled:
                    self.get_logger().warn(self.workspace.message)
            if self.calibration.mode == "absolute" and self.arm_model == "G1ARM5":
                # XR reports wrist orientation. Dex TCP has a half turn about local X.
                # Copy, because an input may return the same frame twice.
                for i, side in enumerate(("left", "right")):
                    if side in self.tool_sides and xr_poses[i] is not None:
                        xr_poses[i] = xr_poses[i].copy()
                        xr_poses[i][:3, 1:3] *= -1
            left_wrist, right_wrist, transitions = self.calibration.update(
                *xr_poses,
                left_robot_pose,
                right_robot_pose,
                left_engaged=left_enabled,
                right_engaged=right_enabled,
                motion_ready=frame.motion_ready,
                stream_healthy=self._arm_xr_stream_healthy(xr_health),
            )
            if self.calibration.message != self.takeover_message:
                self.takeover_message = self.calibration.message
                if self.takeover_message:
                    self.get_logger().warn(self.takeover_message)
                    if "too far" in self.takeover_message:
                        self._notify("warning", [side in self.takeover_message.split()[0]
                                                 for side in ("left", "right")])
            left_arm_enabled = left_enabled and left_wrist is not None
            right_arm_enabled = right_enabled and right_wrist is not None
            any_arm_enabled = left_arm_enabled or right_arm_enabled
            # A refused grip must not take over the hardware arms.
            self.engaged_once |= any_arm_enabled
            arm_hold_reference = self.arm_hold.update(
                current_positions,
                left_arm_enabled,
                right_arm_enabled,
            )
            left_ik_target = (
                left_wrist if left_arm_enabled else left_robot_pose
            )
            right_ik_target = (
                right_wrist if right_arm_enabled else right_robot_pose
            )
            if self.print_debug:
                measured_pose_error = self._measured_pose_error(
                    current_positions,
                    left_ik_target,
                    right_ik_target,
                    left_arm_enabled,
                    right_arm_enabled,
                )
            if any(transitions.values()):
                self._notify("engaged", [transitions["left"], transitions["right"]])
                self.arm_ik.reset(current_positions)
                changed_sides = ",".join(
                    side for side, changed in transitions.items() if changed
                )
                self.get_logger().info(
                    f"Arm tracking engaged for {changed_sides} controller(s) "
                    f"(mode={self.calibration.mode})"
                )
                target_positions = self.arm_hold.apply(
                    current_positions,
                    left_arm_enabled,
                    right_arm_enabled,
                )
            elif (
                any_arm_enabled
                and left_ik_target is not None
                and right_ik_target is not None
            ):
                reference = self._ik_start(current_positions, left_arm_enabled, right_arm_enabled)
                target_positions = self.arm_ik.solve(
                    left_ik_target,
                    right_ik_target,
                    reference,
                    current_velocities,
                )
                self._warn_unreachable(now)
                if target_positions is not None:
                    target_positions = self.approach_limit.apply(
                        target_positions, current_positions,
                        [self.calibration.approaching(side) if enabled else None for side, enabled
                         in (("left", left_arm_enabled), ("right", right_arm_enabled))],
                        1.0 / self.get_parameter("control_rate_hz").value)
                    if self.clearance is not None:
                        target_positions = self.clearance.apply(
                            target_positions, reference, (left_arm_enabled, right_arm_enabled), current_positions,
                            self.approach_limit.caps(1.0 / self.get_parameter("control_rate_hz").value))
                        self.approach_limit.follow(target_positions)
                        if self.clearance.message:
                            self.get_logger().warn(self.clearance.message)
                            self._notify("warning", self.clearance.active)
                    if self.stall is not None and current_velocities is not None:
                        target_positions = self.stall.apply(
                            target_positions, current_positions, current_velocities,
                            (left_arm_enabled, right_arm_enabled), now)
                        if self.stall.message:
                            self.get_logger().error(self.stall.message)
                            self._notify("stop", [h is not None for h in self.stall.held])
                if target_positions is not None and self.ik_reference == "command":
                    # The arm lags a command that was built from the last command. The
                    # controller follows within its own window, so shorten the lead here
                    # instead of letting the jump check stop both arms.
                    lead = .9 * self.safety_gate.max_abs_joint_step_rad
                    target_positions = [m + min(lead, max(-lead, v - m))
                                        for v, m in zip(target_positions, current_positions)]
                target_positions = self.arm_hold.apply(
                    target_positions,
                    left_arm_enabled,
                    right_arm_enabled,
                )
            elif any_controller_enabled and (self.simulation or self.engaged_once):
                target_positions = arm_hold_reference
            if not any_arm_enabled:
                self.approach_limit.last.clear()
                if self.clearance is not None:
                    self.clearance.reset()
                if self.stall is not None:
                    self.stall.since, self.stall.held = [None, None], [None, None]
            self.last_arm_target = (target_positions, left_arm_enabled, right_arm_enabled)

        safe, reasons = self.safety_gate.evaluate(
            self.status,
            frame,
            any_controller_enabled=any_controller_enabled,
            controller_stream_healthy=controller_stream_healthy,
            current_positions=current_positions,
            target_positions=target_positions,
        )
        self._log_safety_changes(safe, reasons)
        if self.record:
            active = safe and not frame.controller.right_a_button and target_positions is not None
            self.record.write(
                tick=stamp.sec + stamp.nanosec*1e-9,
                compute_ms=(time.monotonic()-now)*1000,
                events=xr_debug.get("controller_events"),
                link={k: xr_debug[k] for k in ("seq", "age_ms", "rtt_ms", "calibrated", "lost", "faults")
                      if k in xr_debug},
                clearance=None if self.clearance is None else self.clearance.values, fresh=controller_stream_healthy,
                grip=[float(frame.controller.left_squeeze), float(frame.controller.right_squeeze)],
                trigger=[float(frame.controller.left_trigger), float(frame.controller.right_trigger)],
                gripper={side: ctrl.position for side, ctrl in self.grippers.items()},
                stop=bool(frame.controller.right_a_button), reasons=list(reasons),
                targets=[pose.tolist() if active and pose is not None else None
                         for pose in (left_wrist, right_wrist)],
                hands=self.workspace.hands if active and self.workspace is not None else None,
                command=list(target_positions) if active else None)

        if frame.controller.right_a_button:
            if not self.last_right_a_pressed:
                self.get_logger().warn(
                    "Right A button pressed; holding arms and stopping locomotion"
                )
            self.last_right_a_pressed = True
            self.calibration.reset("right_a_button")
            self.arm_ik.reset(current_positions)
            # Latch once. Following the measured pose would creep down under load.
            if self.stop_hold is None:
                self.stop_hold = current_positions
            if self._can_publish_arm_hold(self.stop_hold) and (self.simulation or self.engaged_once):
                self._publish_arm_target(self.stop_hold, stamp)
            self._publish_loco_stop(stamp)
            self.last_safe = False
            return
        self.last_right_a_pressed = False
        self.stop_hold = None

        if safe:
            if self.enable_arm and target_positions is not None:
                self._publish_arm_target(target_positions, stamp)
            if self.enable_loco:
                self._publish_loco_command(
                    frame, stamp, left_enabled, right_enabled
                )
        else:
            if (self.last_safe and (self.simulation or self.engaged_once)
                    and self._can_publish_arm_hold(arm_hold_reference)):
                self.arm_ik.reset(current_positions)
                self._publish_arm_target(arm_hold_reference, stamp)
            elif (self.gravity is not None and self.engaged_once
                    and self._can_publish_arm_hold(arm_hold_reference)):
                # Keep the latched pose supported. Feedforward expires after 150 ms.
                self._publish_arm_target(arm_hold_reference, stamp)
            self._publish_loco_stop(stamp)
        self.last_safe = safe

        if self.print_debug:
            loco_debug_msg = self.loco_mapper.from_controller(
                frame.controller, stamp, left_enabled, right_enabled
            )
            self._debug_tick(
                frame,
                target_positions,
                measured_pose_error,
                left_enabled,
                right_enabled,
                safe,
                reasons,
                xr_debug,
                xr_health,
                loco_debug_msg,
            )

    def _ik_start(self, measured, left_enabled, right_enabled):
        """Start from the last command, within reach of the measured pose.

        Restarting from delayed feedback every cycle loses part of each step.
        """
        if self.ik_reference == "measured" or self.last_arm_target is None:
            return measured
        last, *was = self.last_arm_target
        if last is None or measured is None:
            return measured
        half = len(measured) // 2
        start = list(measured)
        for side, enabled in enumerate((left_enabled, right_enabled)):
            if enabled and was[side]:
                for k in range(side * half, (side + 1) * half):
                    start[k] = min(measured[k] + .09, max(measured[k] - .09, last[k]))
        return start

    def _notify(self, kind, sides):
        """Short controller vibration, where the input supports it."""
        notify = getattr(self.xr_input, "notify", None)
        if notify is not None and any(sides):
            notify(kind, sides)

    def _warn_unreachable(self, now):
        """Tell the operator once when the solver stays far from the hand."""
        ik = self.arm_ik.diagnostic_snapshot()
        error = max(ik.get("solver_left_position_error_m", 0.),
                    ik.get("solver_right_position_error_m", 0.))
        if error < .02:
            self.unreachable_since = None
        elif self.unreachable_since is None:
            self.unreachable_since = now
        elif now - self.unreachable_since > .5:
            self.unreachable_since = math.inf
            self.get_logger().warn(f"Hand beyond the arm's reach by about {error * 100:.0f} cm. "
                                   "The arm follows as close as it can")

    def _current_positions_for_ik(self):
        if not self.arm_state.has_state:
            return None
        by_name = dict(zip(self.arm_state.joint_names, self.arm_state.positions))
        if not all(name in by_name for name in self.arm_joint_names):
            return None
        return [by_name[name] for name in self.arm_joint_names]

    def _current_velocities_for_ik(self):
        if not self.arm_state.has_state or not self.arm_state.velocities:
            return None
        by_name = dict(zip(self.arm_state.joint_names, self.arm_state.velocities))
        if not all(name in by_name for name in self.arm_joint_names):
            return None
        return [by_name[name] for name in self.arm_joint_names]

    def _publish_arm_target(self, positions, stamp):
        if not self.arm_mapper.valid_shape(positions):
            self.get_logger().warn("Arm target shape is invalid; command skipped")
            return
        msg = self.arm_mapper.from_joint_targets(positions, stamp)
        if self.gravity is not None:
            measured = self._current_positions_for_ik()
            if measured is None or not self.status.lowstate_online:
                return
            ref = measured if self.gravity_reference == "actual" else positions
            fingers = {}
            for name in self.gravity.sliders:
                control = self.grippers.get(name.split("_")[0])
                if control and time.monotonic() - control.feedback_time <= .25:
                    fingers[name] = .040003886 * (min(5.4, max(0., control.position)) / 5.4)
            msg.feedforward_torques = (self.gravity_scale * self.gravity.compute(ref, fingers)).tolist()
        self.arm_command_pub.publish(msg)

    def _can_publish_arm_hold(self, current_positions):
        return (
            self.enable_arm
            and self.status.lowstate_online
            and current_positions is not None
        )

    def _publish_loco_command(
        self, frame, stamp, left_enabled, right_enabled
    ):
        msg = self.loco_mapper.from_controller(
            frame.controller, stamp, left_enabled, right_enabled
        )
        if self.loco_command_pub is not None:
            self.loco_command_pub.publish(msg)
        self.last_loco_allowed = True

    def _publish_loco_stop(self, stamp):
        if not self.enable_loco or not self.last_loco_allowed:
            return
        msg = self.loco_mapper.stop_command(stamp)
        if self.loco_command_pub is not None:
            self.loco_command_pub.publish(msg)
        self.last_loco_allowed = False

    def _log_safety_changes(self, safe, reasons):
        reason_keys = [self._safety_reason_key(reason) for reason in reasons]
        if reason_keys != self.last_safety_reason_keys:
            if safe:
                self.get_logger().info("Safety gate open")
            else:
                self.get_logger().warn("Safety gate closed: " + "; ".join(reasons))
            self.last_safety_reason_keys = reason_keys

    @staticmethod
    def _safety_reason_key(reason):
        if reason.startswith("arm target jump "):
            return "arm target jump"
        return reason

    def _arm_xr_stream_healthy(self, xr_health):
        if not self.get_parameter("enable_xr").value:
            return True
        if self.get_parameter("input_mode").value == "hand":
            return not bool(xr_health.get("hand_stale", False))
        return not bool(xr_health.get("controller_stale", False))

    def _measured_pose_error(
        self,
        current_positions,
        left_target,
        right_target,
        left_enabled,
        right_enabled,
    ):
        errors = self.arm_ik.pose_errors(
            current_positions, left_target, right_target
        )
        if errors is None:
            return None
        return {
            "left_position_m": (
                round(errors["left_position_m"], 5) if left_enabled else None
            ),
            "left_rotation_rad": (
                round(errors["left_rotation_rad"], 5) if left_enabled else None
            ),
            "right_position_m": (
                round(errors["right_position_m"], 5) if right_enabled else None
            ),
            "right_rotation_rad": (
                round(errors["right_rotation_rad"], 5) if right_enabled else None
            ),
        }

    def _debug_tick(
        self,
        frame,
        target_positions,
        measured_pose_error,
        left_enabled,
        right_enabled,
        safe,
        reasons,
        xr_debug,
        xr_health,
        loco_debug_msg,
    ):
        self.debug_tick_count += 1
        rate = max(1.0, float(self.get_parameter("control_rate_hz").value))
        if self.debug_tick_count % max(1, int(rate)) != 0:
            return
        head_pose = self._pose_summary(frame.head_pose)
        left_wrist_pose = self._pose_summary(frame.left_wrist_pose)
        right_wrist_pose = self._pose_summary(frame.right_wrist_pose)
        arm_target = (
            "none"
            if target_positions is None
            else [round(float(value), 3) for value in target_positions]
        )
        self.get_logger().info(
            "debug "
            f"ready={frame.motion_ready} safe={safe} "
            f"lowstate={self.status.lowstate_online} "
            f"arm_state={self.arm_state.has_state} "
            f"target={'yes' if target_positions is not None else 'no'} "
            f"enabled=[left={left_enabled},right={right_enabled}] "
            f"gate={self.safety_gate.snapshot()} "
            f"arm_target={arm_target} "
            f"tracking={self.calibration.snapshot()} "
            f"arm_hold={self.arm_hold.snapshot()} "
            f"measured_pose_error={measured_pose_error} "
            f"ik={self.arm_ik.diagnostic_snapshot()} "
            f"left_trigger={frame.controller.left_trigger:.3f} "
            f"right_trigger={frame.controller.right_trigger:.3f} "
            f"left_squeeze={frame.controller.left_squeeze:.3f} "
            f"right_squeeze={frame.controller.right_squeeze:.3f} "
            f"left_stick={[round(v, 3) for v in frame.controller.left_thumbstick]} "
            f"right_stick={[round(v, 3) for v in frame.controller.right_thumbstick]} "
            f"left_stick_pressed={frame.controller.left_thumbstick_pressed} "
            f"right_stick_pressed={frame.controller.right_thumbstick_pressed} "
            f"right_a_button={frame.controller.right_a_button} "
            f"loco_cmd=[vx={loco_debug_msg.vx:.3f},vy={loco_debug_msg.vy:.3f},omega={loco_debug_msg.omega:.3f}] "
            f"head={head_pose} "
            f"left_wrist={left_wrist_pose} "
            f"right_wrist={right_wrist_pose} "
            f"xr_health={xr_health} "
            f"xr_events={xr_debug} "
            f"reasons={reasons}"
        )

    def _update_xr_health(self, frame, xr_debug):
        if not self.get_parameter("enable_xr").value:
            self.xr_health = {
                "stuck": False,
                "camera_stale": False,
                "controller_stale": False,
                "hand_stale": False,
                "head_pose_stale": False,
                "controller_value_stale": False,
                "controller_command_fresh": True,
                "camera_delta": 0,
                "controller_delta": 0,
                "hand_delta": 0,
                "camera_age_sec": None,
                "controller_age_sec": None,
                "hand_age_sec": None,
                "head_pose_change_age_sec": None,
                "controller_value_change_age_sec": None,
            }
            return self.xr_health

        if not xr_debug:
            self.xr_health = {
                "stuck": False,
                "camera_stale": False,
                "controller_stale": True,
                "hand_stale": False,
                "head_pose_stale": False,
                "controller_value_stale": False,
                "controller_command_fresh": False,
                "camera_delta": 0,
                "controller_delta": 0,
                "hand_delta": 0,
                "camera_age_sec": None,
                "controller_age_sec": None,
                "hand_age_sec": None,
                "head_pose_change_age_sec": None,
                "controller_value_change_age_sec": None,
            }
            return self.xr_health

        now_sec = self._now_sec()
        deltas = {}
        ages = {}
        stale = {}
        for key, prefix in (
            ("camera_events", "camera"),
            ("controller_events", "controller"),
            ("hand_events", "hand"),
        ):
            current = int(xr_debug.get(key, -1))
            previous = self.xr_event_counts[key]
            if current < 0:
                delta = 0
            elif previous is None:
                delta = 0
                self.xr_event_times[key] = now_sec
            else:
                delta = max(0, current - previous)
                if delta > 0:
                    self.xr_event_times[key] = now_sec
            if current >= 0:
                self.xr_event_counts[key] = current

            last_time = self.xr_event_times[key]
            age = None if last_time is None else max(0.0, now_sec - last_time)
            active_stream = key != "hand_events" or self.get_parameter("input_mode").value == "hand"
            is_stale = (
                active_stream
                and bool(frame.motion_ready)
                and current >= 0
                and age is not None
                and age > self.xr_stuck_timeout_sec
            )
            deltas[f"{prefix}_delta"] = delta
            ages[f"{prefix}_age_sec"] = self._round_or_none(age)
            stale[f"{prefix}_stale"] = is_stale

        value_health = self._update_xr_value_health(frame, now_sec)
        controller_count = self.xr_event_counts["controller_events"]
        controller_time = self.xr_event_times["controller_events"]
        controller_age = (
            None
            if controller_time is None
            else max(0.0, now_sec - controller_time)
        )
        controller_command_fresh = controller_stream_is_fresh(
            frame.motion_ready,
            controller_count,
            controller_age,
            self.xr_controller_command_timeout_sec,
        )
        stuck = bool(
            frame.motion_ready
            and value_health["head_pose_stale"]
            and value_health["controller_value_stale"]
        )
        previous_stuck = bool(self.xr_health.get("stuck", False))
        self.xr_health = {
            "stuck": stuck,
            **stale,
            **deltas,
            **ages,
            **value_health,
            "controller_command_fresh": controller_command_fresh,
        }
        if stuck and not previous_stuck:
            self.get_logger().warn(
                "XR data appears stuck; adjust or re-wear the headset "
                f"(health={self.xr_health})"
            )
        elif previous_stuck and not stuck:
            self.get_logger().info("XR data recovered")
        return self.xr_health

    def _update_xr_value_health(self, frame, now_sec):
        signatures = {
            "head_pose": self._pose_signature(frame.head_pose),
            "controller": self._controller_signature(frame.controller),
        }
        result = {}
        for key, prefix in (
            ("head_pose", "head_pose"),
            ("controller", "controller_value"),
        ):
            signature = signatures[key]
            previous = self.xr_value_signatures[key]
            if signature is None:
                age = None
            else:
                if previous != signature:
                    self.xr_value_signatures[key] = signature
                    self.xr_value_times[key] = now_sec
                elif previous is None:
                    self.xr_value_times[key] = now_sec
                age = (
                    None
                    if self.xr_value_times[key] is None
                    else max(0.0, now_sec - self.xr_value_times[key])
                )
            result[f"{prefix}_stale"] = (
                bool(frame.motion_ready)
                and age is not None
                and age > self.xr_stuck_timeout_sec
            )
            result[f"{prefix}_change_age_sec"] = self._round_or_none(age)
        return result

    def _pose_signature(self, pose):
        if pose is None:
            return None
        try:
            values = []
            for row in range(3):
                for col in range(4):
                    values.append(round(float(pose[row][col]), 3))
            return tuple(values)
        except Exception:
            return None

    @staticmethod
    def _controller_signature(controller):
        return (
            round(float(controller.left_trigger), 3),
            round(float(controller.right_trigger), 3),
            round(float(controller.left_squeeze), 3),
            round(float(controller.right_squeeze), 3),
            round(float(controller.left_thumbstick[0]), 3),
            round(float(controller.left_thumbstick[1]), 3),
            round(float(controller.right_thumbstick[0]), 3),
            round(float(controller.right_thumbstick[1]), 3),
            bool(controller.left_thumbstick_pressed),
            bool(controller.right_thumbstick_pressed),
            bool(controller.right_a_button),
        )

    def _now_sec(self):
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

    @staticmethod
    def _round_or_none(value):
        if value is None:
            return None
        return round(float(value), 3)

    def _pose_summary(self, pose):
        if pose is None:
            return "none"
        try:
            pos = [round(float(pose[i][3]), 3) for i in range(3)]
            rpy = [round(value, 3) for value in self._matrix_to_rpy(pose)]
            return f"pos={pos},rpy={rpy}"
        except Exception:
            return "invalid"

    @staticmethod
    def _matrix_to_rpy(pose):
        r00 = float(pose[0][0])
        r10 = float(pose[1][0])
        r20 = float(pose[2][0])
        r21 = float(pose[2][1])
        r22 = float(pose[2][2])
        r11 = float(pose[1][1])
        r12 = float(pose[1][2])

        pitch = math.asin(max(-1.0, min(1.0, -r20)))
        cp = math.cos(pitch)
        if abs(cp) > 1e-6:
            roll = math.atan2(r21, r22)
            yaw = math.atan2(r10, r00)
        else:
            roll = math.atan2(-r12, r11)
            yaw = 0.0
        return [roll, pitch, yaw]


def main(args=None):
    rclpy.init(args=args)
    node = G1XRTeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
