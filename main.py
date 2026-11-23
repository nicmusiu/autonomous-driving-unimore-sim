from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from simulator import FMUWrapper

# -----------------------------
# Configuration
# -----------------------------
fmu_file = Path(__file__).with_name("SportsCarUnimore.fmu")
csv_file = "simulation_results.csv"

start_time = 0.0
stop_time = 10.0
dt = 0.001

throttle = 1.0   # pedal normalised in [0, 1]
brake = 0.0      # pedal normalised in [0, 1]
steering = 0.0   # steering-wheel angle [rad]

# -----------------------------
# FMU variable references
# -----------------------------
input_values = {"throttle": throttle, "brake": brake, "steering": steering}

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

# -----------------------------
# Load / initialize FMU
# -----------------------------
fmu = FMUWrapper(fmu_file)

try:
    fmu.initialize(start_time, stop_time)

    # -----------------------------
    # Step-by-step simulation
    # -----------------------------
    n_steps = int(round((stop_time - start_time) / dt))
    t_out = np.empty(n_steps)
    tat_ms = np.empty(n_steps)
    outputs = {name: np.empty(n_steps) for name in output_names}

    for k in range(n_steps):
        t = start_time + k * dt
        fmu.set_inputs(input_values)
        tat_ms[k] = fmu.step(dt)
        t_out[k] = t + dt
        for name in output_names:
            outputs[name][k] = fmu.get_output(name)

finally:
    fmu.close()

np.savetxt(
    csv_file,
    np.column_stack([t_out, tat_ms, *(outputs[name] for name in output_names)]),
    delimiter=",",
    header=",".join(["time_s", "tat_ms", *output_names]),
    comments="",
)

# -----------------------------
# Print statistics
# -----------------------------
total_step_time_s = np.sum(tat_ms) / 1e3
simulated_time_s = n_steps * dt
rt_factor = simulated_time_s / total_step_time_s

print("\nTAT statistics")
print(f"Simulation time : {simulated_time_s:.3f} s")
print(f"Steps           : {n_steps}")
print(f"Mean TAT        : {np.mean(tat_ms):.3f} ms")
print(f"Min TAT         : {np.min(tat_ms):.3f} ms")
print(f"Max TAT         : {np.max(tat_ms):.3f} ms")
print(f"Total doStep TAT: {total_step_time_s:.3f} s")
print(f"Step size       : {dt * 1e3:.3f} ms")
print(f"RT factor       : {rt_factor:.3f}x")

# -----------------------------
# Plots: 5 stacked diagrams
# -----------------------------
fig, axes = plt.subplots(3, 1, figsize=(12, 12), sharex=True)

axes[0].plot(t_out, tat_ms, label="Turnaround time")
axes[0].axhline(dt * 1e3, color="red", linestyle="--", label="Deadline")
axes[0].set_ylabel("TAT [ms]")
axes[0].legend()

axes[1].plot(t_out, outputs[output_groups["CPU time"][0]], label="CPU time")
axes[1].set_ylabel("CPU time [ms]")

axes[2].plot(t_out, outputs[output_groups["Event Counter"][0]], label="Event Counter")
axes[2].set_ylabel("Event Counter")

fig, axes = plt.subplots(4, 1, figsize=(12, 12), sharex=True)

axes[0].plot(t_out, 3.6 * outputs[output_groups["Vehicle speed"][0]])
axes[0].set_ylabel("Velocity [km/h]")
axes[0].legend()

axes[1].plot(t_out, 9.55 * outputs[output_groups["Engine speed"][0]])
axes[1].set_ylabel("Engine speed [RPM]")

axes[2].step(t_out, outputs[output_groups["Current gear"][0]], where="post")
axes[2].set_ylabel("Gear [-]")

for i, name in enumerate(output_groups["Wheel speeds"], start=1):
    axes[3].plot(t_out, outputs[name], label=f"Wheel {i}")
axes[3].set_ylabel("Wheel speed [rad/s]")
axes[3].legend(ncol=4)

for ax in axes:
    ax.grid(True)
axes[-1].set_xlabel("Time [s]")
fig.suptitle("FMU benchmark: TAT and vehicle signals")
fig.tight_layout()
plt.show()
