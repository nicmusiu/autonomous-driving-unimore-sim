"""Position reset and FMI fault recovery at a communication point."""

from dataclasses import dataclass, replace
from math import isfinite
from time import perf_counter
from typing import Callable

from vehicle_state import VehicleState
from .fmu_wrapper import FMU_RUNTIME_ERRORS, InvalidFMUState


@dataclass(frozen=True)
class PositionReset:
    requested: Callable[[], bool]
    parameters: Callable[[dict, float | None], dict]
    initial_inputs: dict
    report: Callable[[int, bool, VehicleState | None], None]
    output_names: tuple[str, ...] = ()


class ResetRecovery:
    def __init__(self, hooks, fmu, read_names):
        self._hooks = hooks
        self._fmu = fmu
        self._read_names = read_names
        self._latest = None
        self._attempt = 0
        self._reset_failed = False
        self._fault_started = None
        self._fault_state = None

    @property
    def waiting(self):
        return self._fault_state is not None

    def observe(self, values):
        if not self.remember_position(values):
            raise InvalidFMUState("Non-finite ego CoM position")

    def remember_position(self, values):
        if all(isfinite(values[name]) for name in self._read_names[:2]):
            self._latest = {name: values[name] for name in self._read_names}
            return True
        return False

    def _pause(self, sim_time, state, started):
        x, y = (self._latest[name] for name in self._read_names[:2])
        self._fault_started = started
        self._fault_state = replace(state, sim_time=sim_time, position_x=x, position_y=y, applied_command=None)

    def on_failure(self, error, sim_time, state):
        if self._latest is None:
            return False
        print(f"FMU stopped at {sim_time:.3f} s. Waiting for Reset position: {error}", flush=True)
        self._pause(sim_time, state, perf_counter())
        self.report()
        return True

    def report(self):
        self._hooks.report(self._attempt, self._reset_failed, self._fault_state)

    def at_boundary(self, sim_time, stop_time, state, tracking_s):
        """Return elapsed wall time to exclude from pacing after a successful reset."""
        if not self._hooks.requested():
            return None
        self._attempt += 1
        self._reset_failed = False
        started = perf_counter()
        if not self.waiting:
            try:
                self.remember_position(self._fmu.get_outputs(self._read_names))
            except FMU_RUNTIME_ERRORS as error:
                if self._latest is None:
                    raise
                print(f"FMU position read failed at {sim_time:.3f} s: {error}", flush=True)
                self._pause(sim_time, state, started)
        try:
            if self._latest is None:
                raise ValueError("No valid ego position has been received")
            parameters = self._hooks.parameters(self._latest, tracking_s)
        except ValueError as error:
            self._reset_failed = True
            print(f"Position reset rejected at {sim_time:.3f} s: {error}", flush=True)
            self.report()
            return None

        try:
            self._fmu.reinitialize(sim_time, stop_time, parameters, self._hooks.initial_inputs,
                                   recovering=self.waiting)
        except Exception as error:
            self._reset_failed = True
            print(f"Position reset failed at {sim_time:.3f} s: {error}", flush=True)
            if not self.waiting:
                self._pause(sim_time, state, started)
            self.report()
            return None

        paused_since = self._fault_started if self.waiting else started
        self._fault_started = self._fault_state = None
        return paused_since
