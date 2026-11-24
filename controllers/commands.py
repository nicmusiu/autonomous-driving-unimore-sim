from abc import ABC, abstractmethod
from dataclasses import dataclass
from math import isfinite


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
