from csv import writer
from math import isfinite

import numpy as np

from configuration import PlanarPose
from models import load_model

from .csv_logging import csv_value, load_logging_config
from .fmu_wrapper import FMUWrapper
from .simulation_engine import SimulationEngine

FMU_DIAGNOSTICS = ("CPUtime", "EventCounter")

state_variables = {
    "longitudinal_velocity": "vehicle.body.sensors.velocitySensor.v[1]",
    "engine_speed": "controlBus.engineBus.speed",
    "current_gear": "controlBus.transmissionControlBus.currentGear",
    "wheel_angular_velocities": tuple(f"controlBus.wheel_{i}.hubData.w" for i in range(1, 5)),
    "position_x": "totalMass.r_cm_0[1]",
    "position_y": "totalMass.r_cm_0[2]",
    "chassis_x": "vehicle.motion.chassisFrame.r_0[1]",
    "chassis_y": "vehicle.motion.chassisFrame.r_0[2]",
    # The geometry diagnostic verified wheel 3 as rear-left and wheel 4 as rear-right.
    "rear_wheel_centers": tuple(
        tuple(f"vehicle.wheel_{wheel}.wheelBus.hubData.hubFrame.r_0[{axis}]" for axis in (1, 2))
        for wheel in (3, 4)
    ),
    "yaw_matrix": ("vehicle.motion.chassisFrame.R.T[1,1]", "vehicle.motion.chassisFrame.R.T[1,2]"),
    "lateral_velocity": "vehicle.body.sensors.velocitySensor.v[2]",
    "yaw_rate": "vehicle.motion.chassisFrame.R.w[3]",
    "longitudinal_acceleration": "vehicle.body.sensors.accelerationSensor.a[1]",
    "lateral_acceleration": "vehicle.body.sensors.accelerationSensor.a[2]",
}


def planar_initial_parameters(pose: PlanarPose | None):
    """Map the chassis pose for the supplied flat, ground-aligned road."""
    if pose is None:
        return None
    return {
        "vehicle.s_start": float(pose.x),
        "vehicle.w_start": float(pose.y),
        "vehicle.motion.yaw_start": float(pose.yaw),
    }


def _feedback_mapping(fmu):
    def bus_signal(name):
        return name if fmu.has_variable(name) else f"vehicle.{name}"

    return {
        **state_variables,
        "engine_speed": bus_signal(state_variables["engine_speed"]),
        "current_gear": bus_signal(state_variables["current_gear"]),
        "wheel_angular_velocities": tuple(map(bus_signal, state_variables["wheel_angular_velocities"])),
    }


def run_vehicle(
    controller, csv_file, *, archive, duration, fmu_step, controller_period, initial_pose=None,
    telemetry_callback=None, logging=None, real_time=False, tracking_projection=None, startup_command=None,
    model_file=None,
):
    logging = logging or load_logging_config(None, fmu_step)
    signals, aliases = zip(*logging.columns)
    additional = dict(logging.additional_signals)
    diagnostics = tuple(name for name in FMU_DIAGNOSTICS if name in signals)
    inputs = load_model(model_file).fmu_inputs if model_file is not None else None
    fmu = FMUWrapper(archive, initial_parameters=planar_initial_parameters(initial_pose), inputs=inputs)
    bindings = tuple((spec.name, spec.command) for spec in inputs or () if spec.command is not None)

    def command_inputs(command):
        return {name: value for name, field in bindings if (value := getattr(command, field)) is not None}

    if additional:
        try:
            fmu.prepare_outputs(additional)
        except (ValueError, TypeError) as error:
            raise ValueError(f"Invalid additional_signals configuration: {error}") from error
    with open(csv_file, "w", newline="", encoding="utf-8") as stream:
        csv = writer(stream, lineterminator="\n")
        csv.writerow((*aliases, *additional.values()))

        def additional_values(outputs):
            return {name: value if isfinite(value) else None
                    for name in additional if (value := outputs[name]) is not None}

        def publish(state, extra):
            if additional:
                telemetry_callback(state, additional_signals=extra)
            else:
                telemetry_callback(state)

        def acquire(state, outputs, tat_ms):
            extra = additional_values(outputs)
            timing_outputs = {name: outputs[name] for name in diagnostics}
            csv.writerow([*(csv_value(signal, state, timing_outputs, tat_ms) for signal in signals),
                          *(extra.get(name) for name in additional)])
            if telemetry_callback is not None:
                publish(state, extra)

        def publish_initial(state, outputs):
            publish(state, additional_values(outputs))

        engine = SimulationEngine(
            fmu,
            controller,
            dt_fmu=fmu_step,
            dt_controller=controller_period,
            state_variables=_feedback_mapping(fmu),
            command_inputs=command_inputs if inputs is not None else None,
            output_names=tuple(dict.fromkeys((*diagnostics, *additional))),
            sample_callback=acquire,
            dt_sample=logging.sample_period,
            real_time=real_time,
            tracking_projection=tracking_projection,
            startup_command=startup_command,
            startup_telemetry=publish_initial if telemetry_callback is not None else None,
        )
        result = engine.run(0.0, duration)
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

    return result
