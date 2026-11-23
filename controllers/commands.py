from abc import ABC, abstractmethod
from dataclasses import dataclass
from math import isfinite, sin, tau


@dataclass(frozen=True)
class VehicleCommand:
    """Normalized pedal positions and steering-wheel angle in radians."""

    throttle: float
    brake: float
    steering: float

    def __post_init__(self):
        if not 0.0 <= self.throttle <= 1.0:
            raise ValueError("throttle must be in [0, 1]")
        if not 0.0 <= self.brake <= 1.0:
            raise ValueError("brake must be in [0, 1]")
        if not isfinite(self.steering):
            raise ValueError("steering must be finite")


class BaseController(ABC):
    @abstractmethod
    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        """Compute a command at the given simulation time in seconds."""


class ConstantCommandGenerator(BaseController):
    def __init__(self, throttle: float = 0.0, brake: float = 0.0, steering: float = 0.0):
        self._command = VehicleCommand(throttle, brake, steering)

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        return self._command


class SineCommandGenerator(BaseController):
    """Generate sine steering with frequency in Hz and angular parameters in radians."""

    def __init__(
        self,
        *,
        amplitude: float,
        frequency: float,
        phase: float = 0.0,
        offset: float = 0.0,
        throttle: float = 0.0,
        brake: float = 0.0,
    ):
        self._base = VehicleCommand(throttle, brake, offset)
        if not isfinite(amplitude) or amplitude < 0.0:
            raise ValueError("amplitude must be finite and non-negative")
        if not isfinite(frequency) or frequency < 0.0:
            raise ValueError("frequency must be finite and non-negative")
        if not isfinite(phase):
            raise ValueError("phase must be finite")
        self._amplitude = amplitude
        self._frequency = frequency
        self._phase = phase

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        angle = tau * self._frequency * sim_time + self._phase
        steering = self._base.steering + self._amplitude * sin(angle)
        return VehicleCommand(self._base.throttle, self._base.brake, steering)
