from math import isfinite


class ProportionalSpeedController:
    """Convert longitudinal speed error into mutually exclusive pedal commands."""

    def __init__(self, target_speed: float, kp_throttle: float, kp_brake: float):
        for name, value in (("target_speed", target_speed), ("kp_throttle", kp_throttle), ("kp_brake", kp_brake)):
            if type(value) not in (int, float) or not isfinite(value) or value < 0:
                raise ValueError(f"{name} must be a finite, nonnegative number")
        self._target_speed = target_speed
        self._kp_throttle = kp_throttle
        self._kp_brake = kp_brake

    def compute(self, vx: float) -> tuple[float, float]:
        if not isfinite(vx):
            raise ValueError("Proportional speed control requires finite longitudinal velocity")
        error = self._target_speed - vx
        if error > 0:
            return min(self._kp_throttle * error, 1.0), 0.0
        if error < 0:
            return 0.0, min(-self._kp_brake * error, 1.0)
        return 0.0, 0.0
