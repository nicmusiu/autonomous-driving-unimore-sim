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

## Configure

Edit [config/simulation.yaml](config/simulation.yaml) to select a run. Relative paths resolve from the YAML file's directory. Explicit CLI options override the YAML settings.

| Section | Settings |
| --- | --- |
| `simulation` | `fmu_path`, `duration` in seconds, `fmu_step` in seconds, `real_time`, `csv`, `logging_file` |
| `initial_pose` | Omit or use `null` for FMU defaults. Use `x`, `y` in meters and `yaw` in radians for an explicit pose. Use `reference_index` for a zero-based track point with yaw. |
| `scenario` | `track_file` and optional `yaw_unit` (`rad` or `deg`) |
| `model` | `model_file` with static vehicle parameters |
| `controller` | `mode` (`local` or `remote`), `period` in seconds, `endpoint`, `startup_timeout` in seconds (default 30), `connection_timeout_ms`, `response_timeout_ms`, and separate `lateral` and `longitudinal` settings |
| `controller.lateral` | `type: pure_pursuit` and `lookahead_distance` in meters |
| `controller.longitudinal` | `type: proportional`, `target_speed` in m/s, `kp_throttle` and `kp_brake` |
| `telemetry` | `enabled`, `endpoint` |
| `gui` | `refresh_rate` in Hz, `history_size` in received samples |

The controller and acquisition periods both default to 20 ms. Controller communication and telemetry use separate loopback TCP endpoints on ports 5555 and 5556.

Edit [config/logging.yaml](config/logging.yaml) to set `sample_period` in seconds and change the ordered `signals` mapping from internal names to CSV headers. Comment out entries with `#` to disable columns, reorder them to move columns, and edit aliases to rename them. If omitted, `sim_time` is inserted as the first column. Aliases label values in their existing units. The CSV mask applies only to the file.

## External controller

Open the simulator repository and its sibling `autonomous-driving-unimore-control` folder in separate VS Code windows. Keep the run settings in the simulator's `config/simulation.yaml` and the algorithm settings in the controller project's `config/controller.yaml`. Select `controller.mode: remote` and match the controller endpoint, model, track, and yaw units across both files. Edit the simulator YAML as needed for the run. Controller code and tuning stay in the controller workspace.

From the controller workspace, use the simulator's environment. Select proportional or PID speed control in the controller project's YAML.

```sh
source ../autonomous-driving-unimore-sim/.venv/bin/activate
python main.py --config config/controller.yaml
```

Run the GUI and simulator in separate terminals from the simulator workspace using the commands below. The simulator and external controller can start in either order, subject to `controller.startup_timeout` (30 seconds by default). See the [controller project guide](../autonomous-driving-unimore-control/README.md) for the full setup.

## Run

Select `controller.mode: local` to run the built-in controller in the simulator process. Run the GUI and simulator in separate terminals. Starting the GUI first gives its subscription time to connect.

```sh
# GUI terminal
source .venv/bin/activate
python run_gui.py --config config/simulation.yaml

# Simulator terminal
source .venv/bin/activate
python run_simulator.py --config config/simulation.yaml
```

For remote control, set `controller.mode: remote` in the YAML. The simulator and controller server can start in either order. To run the bundled controller server, use

```sh
python run_controller.py --config config/simulation.yaml
```

The simulator initializes at time zero with zero inputs and waits up to `controller.startup_timeout` wall-clock seconds for the first valid command. The GUI can receive the initial state during the wait. The FMU stays paused, CSV sampling begins with the active run, and Ctrl+C cancels the wait.

With a configured track, the dashboard opens in Track Overview. Follow Vehicle keeps global orientation while centering on the car. Ego-centric rotates the track around the vehicle so the nose points up. Both follow modes preserve zoom. Reset View restores the full track. The dashboard shows telemetry freshness and works with both controller modes.

With a configured track, the simulator measures signed lateral and heading errors at each acquisition even in headless runs with publishing disabled. The dashboard shows both errors when available. See the [acquisition and CSV conventions](docs/architecture.md#acquisition-and-csv).

The simulator runs in real time by default, with or without the dashboard. Set `simulation.real_time: false` in YAML for unpaced runs by default. Explicit `--no-real-time` and `--real-time` CLI flags override the YAML.

For headless operation, run the simulator with telemetry disabled.

```sh
python run_simulator.py --config config/simulation.yaml --no-telemetry
```

To run headless as fast as the FMU and controller allow:

```sh
python run_simulator.py --config config/simulation.yaml --no-telemetry --no-real-time
```

Use `--telemetry` to enable dashboard updates if publishing is disabled in YAML. Use `--csv results/run.csv` to choose an output path after creating the ignored `results/` directory. See [controller extension guidance](docs/architecture.md#extending-controllers) for adding lateral or longitudinal implementations.

## Plot CSV logs

```sh
python -m pip install -e ".[plot]"
python plotter.py simulation_results.csv
```

See the [plotter guide](docs/plotter.md) for the expected CSV headers, figures, and timestep reference option.

## Test

```sh
QT_QPA_PLATFORM=offscreen python -B -m unittest discover -s tests -v
```

CI runs the tests with synthetic fixtures and ZeroMQ loopback. Optional checks skip when their local dependencies or the proprietary FMU are unavailable.
