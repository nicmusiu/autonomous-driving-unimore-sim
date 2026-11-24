import numpy as np
from configuration import ControllerConfig, PlanarPose, SimulationConfig
from controllers import ConstantCommandGenerator
from simulator import FMUWrapper
from simulator.simulation_engine import SimulationEngine

# -----------------------------
# Configuration
# -----------------------------
fmu_file = SimulationConfig().fmu_path

start_time = 0.0
stop_time = SimulationConfig().duration
dt = SimulationConfig().fmu_step
dt_controller = ControllerConfig().period


# -----------------------------
# FMU variable references
# -----------------------------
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

# -----------------------------
# Run simulation
# -----------------------------
def planar_initial_parameters(pose: PlanarPose | None):
    """Map the chassis pose for the supplied flat, ground-aligned road."""
    if pose is None:
        return None
    return {
        "vehicle.s_start": float(pose.x),
        "vehicle.w_start": float(pose.y),
        "vehicle.motion.yaw_start": float(pose.yaw),
    }


def run_benchmark(
    controller, csv_file="simulation_results.csv", *, telemetry_callback=None, dt_telemetry=None,
    real_time=False, archive=fmu_file, duration=stop_time, fmu_step=dt,
    controller_period=dt_controller, initial_pose=None,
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
    )
    result = engine.run(start_time, start_time + duration)
    tat_ms = result.tat_ms
    total_loop_time_s = result.total_loop_time_s
    n_steps = len(result.time_s)

    np.savetxt(
        csv_file,
        np.column_stack([result.time_s, tat_ms, *(result.outputs[name] for name in output_names)]),
        delimiter=",",
        header=",".join(["time_s", "tat_ms", *output_names]),
        comments="",
    )

    # -----------------------------
    # Print statistics
    # -----------------------------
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


def plot_benchmark(result):
    import matplotlib.pyplot as plt

    t_out, tat_ms, outputs = result.time_s, result.tat_ms, result.outputs

    timing_fig, timing_axes = plt.subplots(3, 1, figsize=(12, 12), sharex=True)

    timing_axes[0].plot(t_out, tat_ms, label="Turnaround time")
    timing_axes[0].axhline(dt * 1e3, color="red", linestyle="--", label="Deadline")
    timing_axes[0].set_ylabel("TAT [ms]")
    timing_axes[0].legend()

    timing_axes[1].plot(t_out, outputs[output_groups["CPU time"][0]], label="CPU time")
    timing_axes[1].set_ylabel("CPU time [ms]")

    timing_axes[2].plot(t_out, outputs[output_groups["Event Counter"][0]], label="Event Counter")
    timing_axes[2].set_ylabel("Event Counter")

    vehicle_fig, vehicle_axes = plt.subplots(4, 1, figsize=(12, 12), sharex=True)

    vehicle_axes[0].plot(t_out, 3.6 * outputs[output_groups["Vehicle speed"][0]], label="Vehicle speed")
    vehicle_axes[0].set_ylabel("Velocity [km/h]")
    vehicle_axes[0].legend()

    vehicle_axes[1].plot(t_out, 9.55 * outputs[output_groups["Engine speed"][0]])
    vehicle_axes[1].set_ylabel("Engine speed [RPM]")

    vehicle_axes[2].step(t_out, outputs[output_groups["Current gear"][0]], where="post")
    vehicle_axes[2].set_ylabel("Gear [-]")

    for i, name in enumerate(output_groups["Wheel speeds"], start=1):
        vehicle_axes[3].plot(t_out, outputs[name], label=f"Wheel {i}")
    vehicle_axes[3].set_ylabel("Wheel speed [rad/s]")
    vehicle_axes[3].legend(ncol=4)

    for figure, axes, title in [
        (timing_fig, timing_axes, "FMU benchmark: timing diagnostics"),
        (vehicle_fig, vehicle_axes, "FMU benchmark: vehicle signals"),
    ]:
        for ax in axes:
            ax.grid(True)
        axes[-1].set_xlabel("Time [s]")
        figure.suptitle(title)
        figure.tight_layout()
    plt.show()


if __name__ == "__main__":
    controller = ConstantCommandGenerator(throttle=1.0, brake=0.0, steering=0.0)
    plot_benchmark(run_benchmark(controller))
