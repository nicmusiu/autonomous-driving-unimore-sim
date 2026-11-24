# Unimore vehicle simulation

Run a vehicle FMU with Pure Pursuit lateral control and proportional speed control. The simulator runs headless, optionally paced against wall-clock time. A separate read-only dashboard can display the reference track, vehicle pose, dynamics, and driver inputs.

## Install

Use Python 3.12 and a virtual environment. Run the commands from the repository root.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
# Optional desktop dashboard
python -m pip install -e ".[gui]"
```

Supply your own FMI 2.0 Co-Simulation FMU, track JSON and vehicle model JSON. See [the architecture and asset formats](docs/architecture.md). The operational configuration points to local assets that are supplied separately.

## Configure

Edit [config/simulation.json](config/simulation.json) to select a run. Relative JSON paths are resolved from the configuration file's directory. Explicit CLI options override the JSON.

| Section | Settings |
| --- | --- |
| `simulation` | `fmu_path`, `duration` in seconds, `fmu_step` in seconds, `real_time`, `csv` |
| `initial_pose` | Omit or use `null` for FMU defaults. Use `x`, `y` in meters and `yaw` in radians for an explicit pose. Use `reference_index` for a zero-based track point with yaw. |
| `scenario` | `track_file` and optional `yaw_unit` (`rad` or `deg`) |
| `model` | `model_file` with static vehicle parameters |
| `controller` | `mode` (`local` or `remote`), `period` in seconds, `endpoint`, `connection_timeout_ms`, `response_timeout_ms`, and `pure_pursuit` |
| `controller.pure_pursuit` | `lookahead_distance` in meters and `speed_control` containing `target_speed` in m/s, `kp_throttle` and `kp_brake` |
| `telemetry` | `enabled`, `period` in seconds, `endpoint` |
| `gui` | `refresh_rate` in Hz, `history_size` in received samples |

The simulation duration, controller period and enabled telemetry period must align with the FMU step. Controller and telemetry default to 20 ms periods and separate loopback TCP endpoints (ports 5555 and 5556). Changing asset paths selects the files. An FMU also needs the signal names and initialization mapping used by this project.

## Run

Run each command in its own terminal for remote control with the dashboard. Starting the GUI first gives its subscription time to connect.

```sh
python run_controller.py --config config/simulation.json
python run_gui.py --config config/simulation.json
python run_simulator.py --config config/simulation.json --real-time
```

With a configured track, the dashboard opens in Track Overview. Follow Vehicle keeps global orientation while centering on the car. Ego-centric rotates the track around the vehicle so the nose points up. Both follow modes preserve zoom. Reset View restores the full track. The dashboard shows telemetry freshness and works with both controller modes.

With a configured track, the simulator measures signed lateral and heading errors at the telemetry period even in headless runs with publishing disabled. The dashboard shows both errors when available. See the [sampling and CSV conventions](docs/architecture.md#tracking-errors).

For remote headless operation, start the controller and then run:

```sh
python run_simulator.py --config config/simulation.json --no-telemetry --no-real-time
```

For local operation, set `controller.mode` to `"local"` in the JSON and run the same simulator command without a controller process. Use `--telemetry` if you want to connect the dashboard to a local run. Use `--csv results/run.csv` to choose an output path after creating the ignored `results/` directory.

## Test

```sh
QT_QPA_PLATFORM=offscreen python -B -m unittest discover -s tests -v
```

CI runs the tests with synthetic fixtures and ZeroMQ loopback. Optional checks skip when their local dependencies or the proprietary FMU are unavailable.
