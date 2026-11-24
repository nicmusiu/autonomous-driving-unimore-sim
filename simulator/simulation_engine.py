from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import atan2, isfinite
from time import perf_counter, sleep
from typing import TYPE_CHECKING, Callable

import numpy as np

from configuration import step_count as _step_count
from controllers import BaseController, VehicleCommand
from .fmu_wrapper import FMUWrapper

if TYPE_CHECKING:
    from scenarios.projection import TrackingError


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

    @property
    def com_x(self) -> float | None:
        return self.position_x

    @property
    def com_y(self) -> float | None:
        return self.position_y

    @property
    def vx(self) -> float:
        """Chassis-origin longitudinal velocity resolved in chassis axes."""
        return self.longitudinal_velocity

    @property
    def vy(self) -> float | None:
        """Chassis-origin lateral velocity resolved in chassis axes."""
        return self.lateral_velocity


@dataclass
class SimulationResult:
    time_s: np.ndarray
    tat_ms: np.ndarray
    outputs: dict[str, np.ndarray]
    total_loop_time_s: float
    tracking: dict[int, TrackingError] = field(default_factory=dict)


class SimulationEngine:
    def __init__(
        self,
        fmu: FMUWrapper,
        controller: BaseController,
        *,
        dt_fmu: float,
        dt_controller: float,
        state_variables,
        output_names=(),
        telemetry_callback: Callable[[VehicleState], None] | None = None,
        dt_telemetry: float | None = None,
        real_time: bool = False,
        tracking_projection: Callable[[float, float, float], TrackingError] | None = None,
    ):
        """Accept a state mapping keyed by VehicleState fields other than sim_time.

        Map wheel_angular_velocities to four FMU names in wheel order.
        Map rear_wheel_centers to the (X, Y) FMU names of each rear wheel.
        If configured, telemetry starts at initialization and runs at each
        aligned communication point, including the final point if aligned.
        With real_time enabled, wait for each completed step's wall-clock deadline.
        """
        if not isfinite(dt_fmu) or dt_fmu <= 0:
            raise ValueError("dt_fmu must be finite and positive")
        self._controller_steps = _step_count(dt_controller, dt_fmu, "dt_controller")
        if (telemetry_callback is None and tracking_projection is None) != (dt_telemetry is None):
            raise ValueError("Specify dt_telemetry together with telemetry or tracking projection")
        self._telemetry_callback = telemetry_callback
        self._tracking_projection = tracking_projection
        self._telemetry_steps = (
            None if dt_telemetry is None else _step_count(dt_telemetry, dt_fmu, "dt_telemetry")
        )
        self._fmu = fmu
        self._controller = controller
        self._dt_fmu = dt_fmu
        self._real_time = real_time
        self._output_names = tuple(output_names)
        self._state_names = (
            state_variables["longitudinal_velocity"],
            state_variables["engine_speed"],
            state_variables["current_gear"],
            *state_variables["wheel_angular_velocities"],
        )
        if len(self._state_names) != 7:
            raise ValueError("VehicleState requires four wheel angular velocities")
        self._feedback_names = {
            field: state_variables[field] for field in (
                "position_x", "position_y", "chassis_x", "chassis_y", "lateral_velocity", "yaw_rate",
                "longitudinal_acceleration", "lateral_acceleration",
            ) if field in state_variables
        }
        self._yaw_names = tuple(state_variables.get("yaw_matrix", ()))
        if len(self._yaw_names) not in (0, 2):
            raise ValueError("yaw_matrix must contain T11 and T12")
        rear_wheels = tuple(state_variables.get("rear_wheel_centers", ()))
        if rear_wheels and (len(rear_wheels) != 2 or any(len(wheel) != 2 for wheel in rear_wheels)):
            raise ValueError("rear_wheel_centers must contain an (X, Y) signal pair for each rear wheel")
        self._rear_wheel_names = tuple(name for wheel in rear_wheels for name in wheel)
        names = dict.fromkeys(
            (*self._state_names, *self._feedback_names.values(), *self._yaw_names, *self._rear_wheel_names)
        )
        self._initial_state_names = tuple(names)
        self._unrecorded_state_names = tuple(name for name in names if name not in self._output_names)

    def _read_state(self, sim_time, recorded):
        if recorded is None:
            values = self._fmu.get_outputs(self._initial_state_names)
        elif self._unrecorded_state_names:
            values = recorded | self._fmu.get_outputs(self._unrecorded_state_names)
        else:
            values = recorded
        velocity, engine_speed, gear, *wheels = (values[name] for name in self._state_names)
        feedback = {field: values[name] for field, name in self._feedback_names.items()}
        if self._yaw_names:
            t11, t12 = (values[name] for name in self._yaw_names)
            if isfinite(t11) and isfinite(t12) and (t11 or t12):
                feedback["yaw"] = atan2(t12, t11)
        if self._rear_wheel_names:
            left_x, left_y, right_x, right_y = (values[name] for name in self._rear_wheel_names)
            if all(isfinite(value) for value in (left_x, left_y, right_x, right_y)):
                feedback["rear_axle_x"] = (left_x + right_x) * 0.5
                feedback["rear_axle_y"] = (left_y + right_y) * 0.5
        return VehicleState(sim_time, velocity, engine_speed, int(gear), tuple(wheels), **feedback)

    def _monitoring_due(self, step_index):
        return self._telemetry_steps is not None and step_index % self._telemetry_steps == 0

    def _monitor(self, index, state, command, tracking):
        pose = (state.com_x, state.com_y, state.yaw)
        metrics = {}
        if self._tracking_projection is not None and all(value is not None and isfinite(value) for value in pose):
            error = self._tracking_projection(*pose)
            tracking[index] = error
            metrics = dict(tracking_s=error.s, lateral_error=error.lateral_error,
                           heading_error=error.heading_error)
        if self._telemetry_callback is not None:
            self._telemetry_callback(replace(state, applied_command=command, **metrics))

    def run(self, start_time: float, stop_time: float) -> SimulationResult:
        """Initialize, step, and close the FMU, recording post-step samples."""
        n_steps = _step_count(stop_time - start_time, self._dt_fmu, "Simulation duration")
        time_s = np.empty(n_steps)
        tat_ms = np.empty(n_steps)
        outputs = {name: np.empty(n_steps) for name in self._output_names}
        tracking = {}

        try:
            self._fmu.initialize(start_time, stop_time)
            recorded = None
            loop_started = perf_counter()
            for index in range(n_steps):
                sim_time = start_time + index * self._dt_fmu
                controller_due = index % self._controller_steps == 0
                monitoring_due = self._monitoring_due(index)
                if controller_due or monitoring_due:
                    state = self._read_state(sim_time, recorded)
                if controller_due:
                    command = self._controller.compute(sim_time, state)
                    inputs = {
                        "throttle": command.throttle,
                        "brake": command.brake,
                        "steering": command.steering,
                    }
                self._fmu.set_inputs(inputs)
                if monitoring_due:
                    self._monitor(index, state, command, tracking)
                tat_ms[index] = self._fmu.step(self._dt_fmu)
                time_s[index] = sim_time + self._dt_fmu
                recorded = self._fmu.get_outputs(self._output_names)
                for name, value in recorded.items():
                    outputs[name][index] = value
                if self._real_time:
                    deadline = loop_started + (index + 1) * self._dt_fmu
                    remaining = deadline - perf_counter()
                    if remaining > 0:
                        sleep(remaining)
            if self._monitoring_due(n_steps):
                final_state = self._read_state(start_time + n_steps * self._dt_fmu, recorded)
                self._monitor(n_steps, final_state, command, tracking)
            total_loop_time_s = perf_counter() - loop_started
        finally:
            self._fmu.close()

        return SimulationResult(time_s, tat_ms, outputs, total_loop_time_s, tracking)
