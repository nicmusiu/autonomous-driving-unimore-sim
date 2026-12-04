from math import isfinite, tau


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


class AutomaticGearController:
    """Select a gear from engine RPM and the engaged gear reported by the vehicle."""

    def __init__(self, config):
        self._config = config
        self.reset()

    def reset(self):
        self._selected_gear = 1
        self._last_shift_time = None
        self._started = False

    def compute(self, sim_time: float, engine_speed: float, current_gear: int) -> int:
        if not self._started:
            self._started = True
            return self._selected_gear
        if self._last_shift_time is not None and sim_time < self._last_shift_time + self._config.min_shift_time:
            return self._selected_gear
        if not isfinite(engine_speed) or not 1 <= current_gear <= self._config.n_gears:
            return self._selected_gear

        rpm = engine_speed * (60 / tau)
        if rpm > self._config.rpm_up and current_gear < self._config.n_gears:
            gear = current_gear + 1
        elif rpm < self._config.rpm_down and current_gear > 1:
            gear = current_gear - 1
        else:
            return self._selected_gear
        if gear != self._selected_gear:
            self._selected_gear = gear
            self._last_shift_time = sim_time
        return self._selected_gear
