import math
import time

import numpy as np


class CalibrationState:
    """Map each Unitree-normalized XR wrist pose into an independently gated target."""

    MODES = ("absolute", "relative")
    SIDES = ("left", "right")

    def __init__(
        self,
        mode="relative",
        position_scale=1.0,
        rotation_scale=1.0,
        takeover=None,
    ):
        """takeover: optional dict(max_distance_m, speed_mps, turn_rps, min_sec,
        far_distance_m, far_speed_mps).

        In absolute mode a grip blends in. Beyond max_distance_m the arm approaches
        at far_speed_mps while the grip is held. Beyond far_distance_m, or always
        when the far limit is absent, the grip is refused. Speeds are averages.
        The blend peaks at 1.5 times the average.
        """
        self.takeover = takeover
        self.message = ""
        self.mode = str(mode)
        self.position_scale = float(position_scale)
        self.rotation_scale = float(rotation_scale)
        if self.mode not in self.MODES:
            raise ValueError(
                f"Unknown arm tracking mode '{self.mode}'; expected one of {self.MODES}"
            )
        if self.position_scale < 0.0 or self.rotation_scale < 0.0:
            raise ValueError("Arm tracking scales must be non-negative")

        self._sides = {side: self._new_side_state() for side in self.SIDES}

    def update(
        self,
        left_xr_pose,
        right_xr_pose,
        left_robot_pose,
        right_robot_pose,
        left_engaged,
        right_engaged,
        motion_ready,
        stream_healthy=True,
        now=None,
    ):
        self._now = time.monotonic() if now is None else now
        self.message = ""
        if not motion_ready:
            self.reset("xr_motion_not_ready")
            return None, None, {"left": False, "right": False}
        if not stream_healthy:
            self.reset("xr_stream_unhealthy")
            return None, None, {"left": False, "right": False}

        left_target, left_captured = self._update_side(
            "left", left_xr_pose, left_robot_pose, left_engaged
        )
        right_target, right_captured = self._update_side(
            "right", right_xr_pose, right_robot_pose, right_engaged
        )
        return left_target, right_target, {
            "left": left_captured,
            "right": right_captured,
        }

    def reset(self, event="reset"):
        for side in self.SIDES:
            self._reset_side(side, event)

    def approaching(self, side):
        """A takeover is still blending on this side."""
        state = self._sides[side]
        return (state["state"] == "absolute_tracking" and "blend" in state
                and self._now - state["blend"]["start"] < state["blend"]["duration"])

    def snapshot(self):
        return {
            "mode": self.mode,
            **{
                side: {
                    "state": self._sides[side]["state"],
                    "calibrated": self._sides[side]["xr_anchor"] is not None,
                    "capture_count": self._sides[side]["capture_count"],
                    "last_event": self._sides[side]["last_event"],
                }
                for side in self.SIDES
            },
        }

    def _update_side(self, side, xr_pose, robot_pose, engaged):
        if not engaged:
            self._reset_side(side, "squeeze_released")
            return None, False

        xr_value = self._validated_pose(xr_pose)
        if xr_value is None:
            self._reset_side(side, "invalid_xr_pose")
            return None, False

        state = self._sides[side]
        if self.mode == "absolute":
            if self.takeover is not None:
                return self._take_over(side, state, xr_value, robot_pose)
            started = state["state"] != "absolute_tracking"
            state["state"] = "absolute_tracking"
            state["last_event"] = "tracking"
            return xr_value, started

        robot_value = self._validated_pose(robot_pose)
        if robot_value is None:
            self._reset_side(side, "robot_pose_unavailable")
            return None, False

        captured = False
        if state["xr_anchor"] is None:
            state["xr_anchor"] = xr_value
            state["robot_anchor"] = robot_value
            state["capture_count"] += 1
            state["state"] = "relative_tracking"
            state["last_event"] = "anchor_captured"
            captured = True

        return self._relative_target(
            xr_value, state["xr_anchor"], state["robot_anchor"]
        ), captured

    def _take_over(self, side, state, live, robot_pose):
        """Start at the measured TCP pose and fade its offset out."""
        if state["state"] == "takeover_refused":
            self.message = state["refusal"]
            return None, False
        started = state["state"] != "absolute_tracking"
        if started:
            robot = self._validated_pose(robot_pose)
            if robot is None:
                self._reset_side(side, "robot_pose_unavailable")
                return None, False
            shift = robot[:3, 3] - live[:3, 3]
            distance = float(np.linalg.norm(shift))
            far = distance > self.takeover["max_distance_m"]
            if far and distance > self.takeover.get("far_distance_m", 0.):
                words = [f"{abs(v) * 100:.0f} cm {pair[int(v < 0)]}" for v, pair in zip(
                    shift, (("forward", "back"), ("left", "right"), ("up", "down"))) if abs(v) > .05]
                state["state"] = "takeover_refused"
                state["last_event"] = "takeover_refused"
                state["refusal"] = (f"{side} hand too far from the robot. Release, move "
                                    + ", ".join(words) + ", grip again")
                self.message = state["refusal"]
                return None, False
            speed = self.takeover["far_speed_mps" if far else "speed_mps"]
            turn = self._rotation_vector(robot[:3, :3] @ live[:3, :3].T)
            state["blend"] = dict(
                start=self._now, shift=shift, turn=turn,
                duration=max(self.takeover["min_sec"], distance / speed,
                             float(np.linalg.norm(turn)) / self.takeover["turn_rps"]))
            state["approach"] = (f"{side} arm is {distance * 100:.0f} cm away and approaching slowly. "
                                 "Keep holding, release to stop") if far else ""
            state["state"] = "absolute_tracking"
            state["capture_count"] += 1
        state["last_event"] = "tracking"
        blend = state["blend"]
        u = min(1., max(0., (self._now - blend["start"]) / blend["duration"]))
        keep = 1. - u * u * (3. - 2. * u)
        out = live.copy()
        if keep > 0.:
            self.message = self.message or state["approach"]
            out[:3, 3] += keep * blend["shift"]
            out[:3, :3] = self._rotation_matrix(keep * blend["turn"]) @ live[:3, :3]
        return out, started

    @staticmethod
    def _rotation_vector(rotation):
        from scipy.spatial.transform import Rotation
        return Rotation.from_matrix(rotation).as_rotvec()

    @staticmethod
    def _rotation_matrix(vector):
        from scipy.spatial.transform import Rotation
        return Rotation.from_rotvec(vector).as_matrix()

    def _reset_side(self, side, event):
        state = self._sides[side]
        had_state = state["state"] != "disarmed" or state["xr_anchor"] is not None
        state["state"] = "disarmed"
        state["xr_anchor"] = None
        state["robot_anchor"] = None
        if had_state or state["last_event"] != event:
            state["last_event"] = event

    @staticmethod
    def _new_side_state():
        return {
            "state": "disarmed",
            "capture_count": 0,
            "last_event": "initialized",
            "xr_anchor": None,
            "robot_anchor": None,
        }

    def _relative_target(self, current_xr, xr_anchor, robot_anchor):
        result = np.eye(4)
        result[:3, 3] = robot_anchor[:3, 3] + self.position_scale * (
            current_xr[:3, 3] - xr_anchor[:3, 3]
        )
        rotation_delta = current_xr[:3, :3] @ xr_anchor[:3, :3].T
        rotation_delta = self._scale_rotation(rotation_delta, self.rotation_scale)
        result[:3, :3] = rotation_delta @ robot_anchor[:3, :3]
        return result

    @staticmethod
    def _validated_pose(pose):
        if pose is None:
            return None
        try:
            value = np.asarray(pose, dtype=float)
        except (TypeError, ValueError):
            return None
        if value.shape != (4, 4) or not np.all(np.isfinite(value)):
            return None
        rotation = value[:3, :3]
        if np.linalg.det(rotation) < 0.5:
            return None
        if np.linalg.norm(rotation.T @ rotation - np.eye(3)) > 0.1:
            return None
        u, _, vt = np.linalg.svd(rotation)
        projected = u @ vt
        if np.linalg.det(projected) < 0.0:
            u[:, -1] *= -1.0
            projected = u @ vt
        result = value.copy()
        result[:3, :3] = projected
        result[3, :] = [0.0, 0.0, 0.0, 1.0]
        return result

    @staticmethod
    def _scale_rotation(rotation, scale):
        if scale == 1.0:
            return rotation
        trace = float(np.trace(rotation))
        angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) * 0.5)))
        if angle < 1e-9 or scale == 0.0:
            return np.eye(3)

        axis_skew = rotation - rotation.T
        axis = np.array(
            [axis_skew[2, 1], axis_skew[0, 2], axis_skew[1, 0]], dtype=float
        )
        axis_norm = np.linalg.norm(axis)
        if axis_norm < 1e-8:
            eigenvalues, eigenvectors = np.linalg.eig(rotation)
            index = int(np.argmin(np.abs(eigenvalues - 1.0)))
            axis = np.real(eigenvectors[:, index])
            axis_norm = np.linalg.norm(axis)
        axis /= axis_norm

        scaled_angle = scale * angle
        skew = np.array(
            [
                [0.0, -axis[2], axis[1]],
                [axis[2], 0.0, -axis[0]],
                [-axis[1], axis[0], 0.0],
            ]
        )
        return (
            np.eye(3)
            + math.sin(scaled_angle) * skew
            + (1.0 - math.cos(scaled_angle)) * (skew @ skew)
        )
