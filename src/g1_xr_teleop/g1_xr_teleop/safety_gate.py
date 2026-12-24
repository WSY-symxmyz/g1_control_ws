import math


def controller_stream_is_fresh(
    motion_ready,
    event_count,
    event_age_sec,
    timeout_sec,
):
    try:
        event_count = int(event_count)
        event_age_sec = float(event_age_sec)
        timeout_sec = float(timeout_sec)
    except (TypeError, ValueError):
        return False
    return bool(
        motion_ready
        and event_count > 0
        and math.isfinite(event_age_sec)
        and event_age_sec >= 0.0
        and math.isfinite(timeout_sec)
        and timeout_sec > 0.0
        and event_age_sec <= timeout_sec
    )


class SafetyGate:
    def __init__(
        self,
        require_deadman=True,
        squeeze_threshold=0.2,
        max_abs_joint_step_rad=0.2,
    ):
        self.require_deadman = bool(require_deadman)
        self.squeeze_threshold = float(squeeze_threshold)
        self.max_abs_joint_step_rad = float(max_abs_joint_step_rad)
        self._rearm_required = {"left": False, "right": False}
        self._raw_pressed = {"left": False, "right": False}
        self._stream_healthy = True
        if not 0.0 <= self.squeeze_threshold <= 1.0:
            raise ValueError("squeeze_threshold must be in [0.0, 1.0]")

    def controller_enables(self, controller, stream_healthy=True):
        self._stream_healthy = bool(stream_healthy)
        if not self._stream_healthy:
            if self.require_deadman:
                self._rearm_required = {"left": True, "right": True}
            return False, False

        if not self.require_deadman:
            return True, True

        self._raw_pressed = {
            "left": (
                False
                if controller is None
                else self._squeeze_pressed(controller.left_squeeze)
            ),
            "right": (
                False
                if controller is None
                else self._squeeze_pressed(controller.right_squeeze)
            ),
        }
        enabled = {}
        for side in ("left", "right"):
            if self._rearm_required[side]:
                if not self._raw_pressed[side]:
                    self._rearm_required[side] = False
                enabled[side] = False
            else:
                enabled[side] = self._raw_pressed[side]
        return enabled["left"], enabled["right"]

    def evaluate(
        self,
        status,
        frame,
        any_controller_enabled=False,
        controller_stream_healthy=True,
        current_positions=None,
        target_positions=None,
    ):
        reasons = []
        if status is None:
            reasons.append("controller status unavailable")
        elif not status.lowstate_online:
            reasons.append("lowstate offline")

        if frame is None:
            reasons.append("XR frame unavailable")
        elif not frame.motion_ready:
            reasons.append("XR motion data not ready")
            if getattr(frame, "note", ""):
                reasons.append(frame.note)

        if not controller_stream_healthy:
            reasons.append("XR controller command stream stale")
        elif self.require_deadman and not any_controller_enabled:
            if self.rearm_required_sides():
                sides = ",".join(self.rearm_required_sides())
                reasons.append(f"release squeeze to re-arm: {sides}")
            else:
                reasons.append("left/right squeeze not pressed")

        if target_positions is not None:
            if any(not math.isfinite(float(value)) for value in target_positions):
                reasons.append("arm target contains non-finite value")
            if current_positions and len(current_positions) == len(target_positions):
                largest_step = max(
                    abs(float(target) - float(current))
                    for target, current in zip(target_positions, current_positions)
                )
                if largest_step > self.max_abs_joint_step_rad:
                    reasons.append(
                        f"arm target jump {largest_step:.3f} rad exceeds limit"
                    )

        return len(reasons) == 0, reasons

    def require_release(self):
        """Both grips must be released before either side is enabled again."""
        if self.require_deadman:
            self._rearm_required = {"left": True, "right": True}

    def rearm_required_sides(self):
        return [
            side
            for side in ("left", "right")
            if self._rearm_required[side]
        ]

    def snapshot(self):
        return {
            "stream_healthy": self._stream_healthy,
            "raw_pressed": dict(self._raw_pressed),
            "rearm_required": dict(self._rearm_required),
        }

    def _squeeze_pressed(self, value):
        try:
            value = float(value)
        except (TypeError, ValueError):
            return False
        return math.isfinite(value) and value >= self.squeeze_threshold
