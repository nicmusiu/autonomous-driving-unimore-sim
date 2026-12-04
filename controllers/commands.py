from abc import ABC, abstractmethod
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class VehicleCommand:
    """Normalized pedal positions and steering-wheel angle in radians."""

    throttle: float
    brake: float
    steering: float
    gear: int | None = None

    def __post_init__(self):
        if not 0.0 <= self.throttle <= 1.0:
            raise ValueError("throttle must be in [0, 1]")
        if not 0.0 <= self.brake <= 1.0:
            raise ValueError("brake must be in [0, 1]")
        if not isfinite(self.steering):
            raise ValueError("steering must be finite")
        if self.gear is not None and (type(self.gear) is not int or not -(2**31) <= self.gear < 2**31):
            raise ValueError("gear must be a signed 32-bit integer")


class BaseController(ABC):
    def reset(self):
        """Clear state associated with the previous ego instance."""

    @abstractmethod
    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        """Compute a command at the given simulation time in seconds."""
