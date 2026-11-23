from dataclasses import dataclass
from math import isclose, isfinite
from time import perf_counter
from typing import Callable

import numpy as np

from controllers import BaseController
from .fmu_wrapper import FMUWrapper


@dataclass(frozen=True)
class VehicleState:
    """Vehicle signals at a communication point, with time in seconds."""

    sim_time: float
    longitudinal_velocity: float
    engine_speed: float
    current_gear: int
    wheel_angular_velocities: tuple[float, float, float, float]


@dataclass
class SimulationResult:
    time_s: np.ndarray
    tat_ms: np.ndarray
    outputs: dict[str, np.ndarray]
    total_loop_time_s: float


def _step_count(duration, dt_fmu, label):
    ratio = duration / dt_fmu
    if isfinite(ratio):
        count = round(ratio)
        if count > 0 and isclose(ratio, count, rel_tol=0.0, abs_tol=1e-9):
            return count
    raise ValueError(f"{label} must be a positive integer multiple of dt_fmu")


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
    ):
        """Accept a state mapping keyed by VehicleState fields other than sim_time.

        Map wheel_angular_velocities to four FMU names in wheel order.
        If configured, telemetry starts at initialization and runs at each
        aligned communication point, including the final point if aligned.
        """
        if not isfinite(dt_fmu) or dt_fmu <= 0:
            raise ValueError("dt_fmu must be finite and positive")
        self._controller_steps = _step_count(dt_controller, dt_fmu, "dt_controller")
        if (telemetry_callback is None) != (dt_telemetry is None):
            raise ValueError("Specify telemetry_callback and dt_telemetry together")
        self._telemetry_callback = telemetry_callback
        self._telemetry_steps = (
            None if dt_telemetry is None else _step_count(dt_telemetry, dt_fmu, "dt_telemetry")
        )
        self._fmu = fmu
        self._controller = controller
        self._dt_fmu = dt_fmu
        self._output_names = tuple(output_names)
        self._state_names = (
            state_variables["longitudinal_velocity"],
            state_variables["engine_speed"],
            state_variables["current_gear"],
            *state_variables["wheel_angular_velocities"],
        )
        if len(self._state_names) != 7:
            raise ValueError("VehicleState requires four wheel angular velocities")

    def _read_state(self, sim_time):
        values = self._fmu.get_outputs(self._state_names)
        velocity, engine_speed, gear, *wheels = (values[name] for name in self._state_names)
        return VehicleState(sim_time, velocity, engine_speed, int(gear), tuple(wheels))

    def _telemetry_due(self, step_index):
        return self._telemetry_steps is not None and step_index % self._telemetry_steps == 0

    def run(self, start_time: float, stop_time: float) -> SimulationResult:
        """Initialize, step, and close the FMU, recording post-step samples."""
        n_steps = _step_count(stop_time - start_time, self._dt_fmu, "Simulation duration")
        time_s = np.empty(n_steps)
        tat_ms = np.empty(n_steps)
        outputs = {name: np.empty(n_steps) for name in self._output_names}

        try:
            self._fmu.initialize(start_time, stop_time)
            loop_started = perf_counter()
            for index in range(n_steps):
                sim_time = start_time + index * self._dt_fmu
                controller_due = index % self._controller_steps == 0
                telemetry_due = self._telemetry_due(index)
                if controller_due or telemetry_due:
                    state = self._read_state(sim_time)
                if controller_due:
                    command = self._controller.compute(sim_time, state)
                    inputs = {
                        "throttle": command.throttle,
                        "brake": command.brake,
                        "steering": command.steering,
                    }
                if telemetry_due:
                    self._telemetry_callback(state)

                self._fmu.set_inputs(inputs)
                tat_ms[index] = self._fmu.step(self._dt_fmu)
                time_s[index] = sim_time + self._dt_fmu
                for name, value in self._fmu.get_outputs(self._output_names).items():
                    outputs[name][index] = value
            if self._telemetry_due(n_steps):
                self._telemetry_callback(self._read_state(start_time + n_steps * self._dt_fmu))
            total_loop_time_s = perf_counter() - loop_started
        finally:
            self._fmu.close()

        return SimulationResult(time_s, tat_ms, outputs, total_loop_time_s)
