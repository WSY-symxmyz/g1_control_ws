import math


class ArmHoldState:
    """Latch each arm's measured joints when its tracking gate closes."""

    def __init__(self, joint_count):
        self.joint_count = int(joint_count)
        if self.joint_count <= 0 or self.joint_count % 2 != 0:
            raise ValueError("joint_count must be a positive even number")
        self.split = self.joint_count // 2
        self._enabled = {"left": False, "right": False}
        self._held = {"left": None, "right": None}

    def update(self, current_positions, left_enabled, right_enabled):
        current = self._validated_positions(current_positions)
        if current is None:
            return None

        enables = {
            "left": bool(left_enabled),
            "right": bool(right_enabled),
        }
        for side, enabled in enables.items():
            start, end = self._bounds(side)
            if enabled:
                self._held[side] = None
            elif self._enabled[side] or self._held[side] is None:
                self._held[side] = current[start:end]
            self._enabled[side] = enabled

        return self.apply(current, left_enabled, right_enabled)

    def apply(self, target_positions, left_enabled, right_enabled):
        target = self._validated_positions(target_positions)
        if target is None:
            return None

        enables = {
            "left": bool(left_enabled),
            "right": bool(right_enabled),
        }
        result = list(target)
        for side, enabled in enables.items():
            held = self._held[side]
            if not enabled and held is not None:
                start, end = self._bounds(side)
                result[start:end] = held
        return result

    def snapshot(self):
        return {
            side: {
                "enabled": self._enabled[side],
                "latched": self._held[side] is not None,
                "positions": (
                    None
                    if self._held[side] is None
                    else [round(value, 3) for value in self._held[side]]
                ),
            }
            for side in ("left", "right")
        }

    def _validated_positions(self, positions):
        if positions is None or len(positions) != self.joint_count:
            return None
        try:
            values = [float(value) for value in positions]
        except (TypeError, ValueError):
            return None
        if any(not math.isfinite(value) for value in values):
            return None
        return values

    def _bounds(self, side):
        if side == "left":
            return 0, self.split
        return self.split, self.joint_count
