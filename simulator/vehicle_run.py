import numpy as np

from configuration import PlanarPose

from .fmu_wrapper import FMUWrapper
from .simulation_engine import SimulationEngine

# Outputs: vehicle speed, engine speed, gear and wheel angular speeds
output_groups = {
    "Vehicle speed": ["vehicle.body.sensors.velocitySensor.v[1]"],
    "Engine speed": ["controlBus.engineBus.speed"],
    "Current gear": ["controlBus.transmissionControlBus.currentGear"],
    "Wheel speeds": [f"controlBus.wheel_{i}.hubData.w" for i in range(1, 5)],
    "CPU time": ["CPUtime"],
    "Event Counter": ["EventCounter"],
}
output_names = [name for group in output_groups.values() for name in group]
state_variables = {
    "longitudinal_velocity": output_groups["Vehicle speed"][0],
    "engine_speed": output_groups["Engine speed"][0],
    "current_gear": output_groups["Current gear"][0],
    "wheel_angular_velocities": output_groups["Wheel speeds"],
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


def run_vehicle(
    controller, csv_file, *, archive, duration, fmu_step, controller_period, initial_pose=None,
    telemetry_callback=None, dt_telemetry=None, real_time=False, tracking_projection=None,
):
    engine = SimulationEngine(
        FMUWrapper(archive, initial_parameters=planar_initial_parameters(initial_pose)),
        controller,
        dt_fmu=fmu_step,
        dt_controller=controller_period,
        state_variables=state_variables,
        output_names=output_names,
        telemetry_callback=telemetry_callback,
        dt_telemetry=dt_telemetry,
        real_time=real_time,
        tracking_projection=tracking_projection,
    )
    result = engine.run(0.0, duration)
    tat_ms = result.tat_ms
    total_loop_time_s = result.total_loop_time_s
    n_steps = len(result.time_s)

    tracking_columns = np.full((n_steps, 3), np.nan)
    for index, error in result.tracking.items():
        if index > 0:
            tracking_columns[index - 1] = error.s, error.lateral_error, error.heading_error
    np.savetxt(
        csv_file,
        np.column_stack([result.time_s, tat_ms, *(result.outputs[name] for name in output_names),
                         tracking_columns]),
        delimiter=",",
        header=",".join(["time_s", "tat_ms", *output_names, "tracking_s_m", "lateral_error_m",
                         "heading_error_rad"]),
        comments="",
    )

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
