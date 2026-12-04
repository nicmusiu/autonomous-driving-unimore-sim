from __future__ import annotations

from dataclasses import dataclass, replace
from math import atan2, isfinite
from time import perf_counter, sleep
from typing import TYPE_CHECKING, Callable

import numpy as np

from configuration import step_count as _step_count
from controllers import BaseController, VehicleCommand
from vehicle_state import VehicleState
from .fmu_wrapper import FMU_RUNTIME_ERRORS, FMUWrapper, InvalidFMUState
from .position_reset import PositionReset, ResetRecovery

if TYPE_CHECKING:
    from scenarios.projection import TrackingError


@dataclass
class SimulationResult:
    tat_ms: np.ndarray
    total_loop_time_s: float


class SimulationEngine:
    def __init__(
        self,
        fmu: FMUWrapper,
        controller: BaseController,
        *,
        dt_fmu: float,
        dt_controller: float,
        state_variables,
        command_inputs: Callable[[VehicleCommand], dict] | None = None,
        step_inputs: Callable[[float, dict], dict] | None = None,
        step_output_names=(),
        output_names=(),
        sample_callback: Callable[[VehicleState, dict, float | None], None] | None = None,
        dt_sample: float | None = None,
        real_time: bool = False,
        tracking_projection: Callable[[float, float, float], TrackingError] | None = None,
        startup_command: Callable[[VehicleState, Callable[[], None] | None], VehicleCommand] | None = None,
        startup_telemetry: Callable[[VehicleState, dict], None] | None = None,
        position_reset: PositionReset | None = None,
    ):
        """Accept a state mapping keyed by VehicleState fields other than sim_time.

        Map wheel_angular_velocities to four FMU names in wheel order.
        A missing wheel output may be mapped to None and is reported as zero.
        Map rear_wheel_centers to the (X, Y) FMU names of each rear wheel.
        If configured, acquisition starts at initialization and runs at each
        aligned communication point, including the final point if aligned.
        Step inputs receive elapsed simulation time and fresh step outputs at every FMU step.
        With real_time enabled, wait for each completed step's wall-clock deadline.
        """
        if not isfinite(dt_fmu) or dt_fmu <= 0:
            raise ValueError("dt_fmu must be finite and positive")
        self._controller_steps = _step_count(dt_controller, dt_fmu, "dt_controller")
        if (sample_callback is None) != (dt_sample is None):
            raise ValueError("Specify sample_callback and dt_sample together")
        self._sample_callback = sample_callback
        self._tracking_projection = tracking_projection
        self._startup_command = startup_command
        self._startup_telemetry = startup_telemetry
        self._position_reset = position_reset
        self._generation = None
        self._tracking_s = None
        self._sample_steps = (
            None if dt_sample is None else _step_count(dt_sample, dt_fmu, "dt_sample")
        )
        self._fmu = fmu
        self._controller = controller
        self._command_inputs = command_inputs
        self._step_inputs = step_inputs
        self._reset_read_names = (
            (state_variables["position_x"], state_variables["position_y"], *position_reset.output_names)
            if position_reset is not None else ()
        )
        self._step_read_names = tuple(dict.fromkeys((*step_output_names, *self._reset_read_names)))
        self._dt_fmu = dt_fmu
        self._real_time = real_time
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
        self._state_read_names = tuple(dict.fromkeys(
            (*(name for name in names if name is not None), *self._step_read_names)
        ))
        self._output_names = tuple(output_names)
        self._sample_read_names = tuple(dict.fromkeys((*self._state_read_names, *self._output_names)))

    def _map_command(self, command):
        if self._command_inputs is not None:
            return self._command_inputs(command)
        return {name: getattr(command, name) for name in ("throttle", "brake", "steering")}

    def _make_state(self, sim_time, values):
        velocity, engine_speed, gear = (values[name] for name in self._state_names[:3])
        wheels = tuple(0.0 if name is None else values[name] for name in self._state_names[3:])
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
        return VehicleState(sim_time, velocity, engine_speed, int(gear), wheels,
                            reset_generation=self._generation, **feedback)

    def _sample_due(self, step_index):
        return self._sample_steps is not None and step_index % self._sample_steps == 0

    def _sample_state(self, state, command):
        pose = (state.com_x, state.com_y, state.yaw)
        metrics = {}
        if self._tracking_projection is not None and all(value is not None and isfinite(value) for value in pose):
            error = self._tracking_projection(*pose)
            self._tracking_s = error.s
            metrics = dict(tracking_s=error.s, lateral_error=error.lateral_error,
                           heading_error=error.heading_error)
        return replace(state, applied_command=command, **metrics)

    def _acquire(self, state, command, values, step_tat):
        self._sample_callback(self._sample_state(state, command),
                              {name: values[name] for name in self._output_names}, step_tat)

    def run(self, start_time: float, stop_time: float) -> SimulationResult:
        """Run the FMU and acquire timestamped samples on the configured grid."""
        n_steps = _step_count(stop_time - start_time, self._dt_fmu, "Simulation duration")
        tat_ms = np.empty(n_steps)

        reset = self._position_reset
        self._generation = self._tracking_s = None
        recovery = ResetRecovery(reset, self._fmu, self._reset_read_names) if reset is not None else None
        state = VehicleState(start_time, 0.0, 0.0, 1, (0.0,) * 4)

        try:
            self._fmu.initialize(start_time, stop_time)
            if self._startup_command is not None:
                initial_command = None
                if self._command_inputs is None:
                    initial_command = VehicleCommand(0.0, 0.0, 0.0)
                    self._fmu.set_inputs(self._map_command(initial_command))
                names = (
                    self._sample_read_names if self._sample_due(0) or self._startup_telemetry is not None
                    else self._state_read_names
                )
                values = self._fmu.get_outputs(names)
                state = self._make_state(start_time, values)
                if recovery is not None:
                    recovery.remember_position(values)
                publish_initial = None
                if self._startup_telemetry is not None:
                    snapshot = self._sample_state(state, initial_command)
                    outputs = {name: values[name] for name in self._output_names}

                    def publish_initial():
                        self._startup_telemetry(snapshot, outputs)

                command = self._startup_command(state, publish_initial)
            measured_start = loop_started = perf_counter()
            index = 0
            acquired = False
            while index < n_steps:
                sim_time = start_time + index * self._dt_fmu
                restarted = False
                if recovery is not None:
                    paused_since = recovery.at_boundary(sim_time, stop_time, state, self._tracking_s)
                    if paused_since is not None:
                        restarted = True
                        self._controller.reset()
                        self._generation = (self._generation or 0) + 1
                        state = replace(state, reset_generation=self._generation)
                        self._tracking_s = None
                        loop_started += perf_counter() - paused_since
                        recovery.report()
                    if recovery.waiting:
                        recovery.report()
                        sleep(0.1)
                        continue

                controller_due = restarted or index % self._controller_steps == 0
                sample_due = self._sample_due(index)
                startup_complete = not restarted and index == 0 and self._startup_command is not None
                try:
                    if not startup_complete and (controller_due or sample_due):
                        values = self._fmu.get_outputs(
                            self._sample_read_names if sample_due else self._state_read_names)
                    elif not startup_complete and self._step_read_names:
                        values = self._fmu.get_outputs(self._step_read_names)
                    if recovery is not None:
                        recovery.observe(values)
                    if not startup_complete and (controller_due or sample_due):
                        snapshot = self._make_state(sim_time, values)
                        if reset is not None and not all(map(isfinite, (
                            snapshot.vx, snapshot.engine_speed, *snapshot.wheel_angular_velocities,
                        ))):
                            raise InvalidFMUState("Non-finite ego velocity, engine speed or wheel speed")
                        state = snapshot
                    if controller_due:
                        if not startup_complete:
                            command = self._controller.compute(sim_time, state)
                        inputs = self._map_command(command)
                    step_inputs = inputs
                    if self._step_inputs is not None:
                        loads = reset.initial_inputs if restarted else self._step_inputs(index * self._dt_fmu, values)
                        step_inputs = {**loads, **inputs} if restarted else {**inputs, **loads}
                    self._fmu.set_inputs(step_inputs)
                    if sample_due and not acquired:
                        self._acquire(state, command, values, tat_ms[index - 1] if index else None)
                        acquired = True
                    tat_ms[index] = self._fmu.step(self._dt_fmu)
                except FMU_RUNTIME_ERRORS as error:
                    if recovery is None or not recovery.on_failure(error, sim_time, state):
                        raise
                    continue

                index += 1
                acquired = False
                if self._real_time:
                    deadline = loop_started + index * self._dt_fmu
                    remaining = deadline - perf_counter()
                    if remaining > 0:
                        sleep(remaining)
            if self._sample_due(n_steps):
                values = self._fmu.get_outputs(self._sample_read_names)
                final_state = self._make_state(start_time + n_steps * self._dt_fmu, values)
                self._acquire(final_state, command, values, tat_ms[-1])
            total_loop_time_s = perf_counter() - measured_start
        finally:
            if recovery is None or not recovery.waiting:
                self._fmu.close()
            else:
                self._fmu.close(terminate=False)

        return SimulationResult(tat_ms, total_loop_time_s)
