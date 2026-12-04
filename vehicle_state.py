"""Vehicle feedback shared by the simulator and controller protocol."""

from __future__ import annotations

from dataclasses import dataclass

from controllers import VehicleCommand


@dataclass(frozen=True)
class VehicleState:
    """Vehicle signals at a communication point, with time in seconds."""

    sim_time: float
    longitudinal_velocity: float
    engine_speed: float
    current_gear: int
    wheel_angular_velocities: tuple[float, float, float, float]
    position_x: float | None = None
    position_y: float | None = None
    yaw: float | None = None
    lateral_velocity: float | None = None
    yaw_rate: float | None = None
    longitudinal_acceleration: float | None = None
    lateral_acceleration: float | None = None
    applied_command: VehicleCommand | None = None
    chassis_x: float | None = None
    chassis_y: float | None = None
    rear_axle_x: float | None = None
    rear_axle_y: float | None = None
    tracking_s: float | None = None
    lateral_error: float | None = None
    heading_error: float | None = None
    reset_generation: int | None = None

    @property
    def com_x(self) -> float | None:
        return self.position_x

    @property
    def com_y(self) -> float | None:
        return self.position_y

    @property
    def vx(self) -> float:
        """Longitudinal velocity feedback in vehicle axes."""
        return self.longitudinal_velocity

    @property
    def vy(self) -> float | None:
        """Lateral velocity feedback in vehicle axes."""
        return self.lateral_velocity


