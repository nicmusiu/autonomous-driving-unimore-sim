"""Acquisition output and timing summaries for a vehicle run."""

from csv import writer
from math import isfinite

import numpy as np

from communication.runtime_control import FMU_WAITING, OPPONENTS_ENABLED, RESET_ATTEMPT, RESET_FAILED, opponent_pose_keys
from .csv_logging import csv_value


FMU_DIAGNOSTICS = ("CPUtime", "EventCounter")


class VehicleOutput:
    def __init__(self, stream, logging, telemetry_callback, telemetry_signals,
                 *, opponent_snapshot=None, position_reset=False):
        self._csv = writer(stream, lineterminator="\n")
        self._signals, aliases = zip(*logging.columns)
        self._additional = dict(logging.additional_signals)
        self._diagnostics = tuple(name for name in FMU_DIAGNOSTICS if name in self._signals)
        self.output_names = tuple(dict.fromkeys((*self._diagnostics, *self._additional, *telemetry_signals.values())))
        self._telemetry = telemetry_callback
        self._telemetry_signals = telemetry_signals
        self._opponent_snapshot = opponent_snapshot
        self._reset_status = {RESET_ATTEMPT: 0, RESET_FAILED: False, FMU_WAITING: False} if position_reset else {}
        self._csv.writerow((*aliases, *self._additional.values()))

    def _additional_values(self, outputs):
        return {name: value if isfinite(value) else None
                for name in self._additional if (value := outputs[name]) is not None}

    def _publish(self, state, extra, outputs):
        extra.update({key: outputs[name] for key, name in self._telemetry_signals.items()
                      if name in outputs and isfinite(outputs[name])})
        if self._opponent_snapshot is not None:
            enabled, bodies = self._opponent_snapshot(state.sim_time)
            extra[OPPONENTS_ENABLED] = enabled
            for index, body in enumerate(bodies):
                extra.update(zip(opponent_pose_keys(index), (*body.center_of_mass, body.yaw), strict=True))
        extra.update(self._reset_status)
        if self._additional or self._telemetry_signals or self._opponent_snapshot is not None or self._reset_status:
            self._telemetry(state, additional_signals=extra)
        else:
            self._telemetry(state)

    def acquire(self, state, outputs, tat_ms):
        extra = self._additional_values(outputs)
        timing = {name: outputs[name] for name in self._diagnostics}
        self._csv.writerow([*(csv_value(name, state, timing, tat_ms) for name in self._signals),
                            *(extra.get(name) for name in self._additional)])
        if self._telemetry is not None:
            self._publish(state, extra, outputs)

    def publish_initial(self, state, outputs):
        self._publish(state, self._additional_values(outputs), outputs)

    def report_reset(self, attempt, failed, fault_state):
        self._reset_status.update({RESET_ATTEMPT: attempt, RESET_FAILED: failed, FMU_WAITING: fault_state is not None})
        if fault_state is not None:
            self._publish(fault_state, {}, {})


def print_timing(result, fmu_step):
    tat_ms = result.tat_ms
    total_loop_time_s = result.total_loop_time_s
    n_steps = len(tat_ms)

    total_step_time_s = np.sum(tat_ms) / 1e3
    simulated_time_s = n_steps * fmu_step
    print("\nFMU doStep timing")
    print(f"Simulation time : {simulated_time_s:.3f} s")
    print(f"Steps           : {n_steps}")
    print(f"Mean TAT        : {np.mean(tat_ms):.3f} ms")
    print(f"Min TAT         : {np.min(tat_ms):.3f} ms")
    print(f"Max TAT         : {np.max(tat_ms):.3f} ms")
    print(f"Total doStep TAT: {total_step_time_s:.3f} s")
    print(f"Step size       : {fmu_step * 1e3:.3f} ms")
    print(f"RT factor       : {simulated_time_s / total_step_time_s:.3f}x")

    print("\nSimulation loop timing")
    print(f"Total wall time : {total_loop_time_s:.3f} s")
    print(f"Mean iteration  : {total_loop_time_s * 1e3 / n_steps:.3f} ms")
    print(f"RT factor       : {simulated_time_s / total_loop_time_s:.3f}x")
