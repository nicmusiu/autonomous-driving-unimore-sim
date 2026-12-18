# Unimore Vehicle Simulation

FMU-based vehicle simulation framework supporting both built-in and external controllers, real-time and unpaced execution, CSV data logging, and an optional telemetry dashboard.

The built-in controller implements Pure Pursuit lateral control and proportional speed control. External controllers can be developed and executed independently of the simulator.

## Install

Use Python 3.12 and a virtual environment. Run the commands from the repository root.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
# Optional desktop dashboard
python -m pip install -e ".[gui]"
```

## Select a vehicle

Set `model.model_file` in [config/simulation.yaml](config/simulation.yaml). Paths inside each profile resolve from its own directory. See the [configuration migration table](docs/architecture.md#model-profiles).

| Profile | Required for simulation |
| --- | --- |
| [models/educational/model.yaml](config/models/educational/model.yaml) | Local `SportCarUnimore_collision.fmu`. No CRG, native bridge or tire files are needed. |
<!-- | [models/a2rl/model.yaml](config/models/a2rl/model.yaml) | A2RL four-brake archive, its external resources and the [OpenCRG bridge](docs/crg-initialization.md#setup). Set `collision.enabled: true` in `config/simulation.yaml` for physical collisions. | -->

The 3D viewer also needs the OBJ referenced by the profile. Headless runs and the 2D viewer can omit CAD assets. Restart the GUI after switching profiles. Each profile keeps its local CAD files under `config/models/<profile>/assets/`.

The 2D viewer loads the optional `visualization.sprite_path: assets/vehicle_top.png` once from the selected profile directory. Keep the [PNG registration metadata](docs/architecture.md#2d-vehicle-sprites) intact when copying the image. Without a readable sprite the viewer draws a neutral vehicle outline.

| Profile | `visualization.mesh_path` in `model.yaml` |
| --- | --- |
| educational | `assets/Nissan Altima 2013.obj` |
<!-- | a2rl | `assets/superformula_a2rl_v2.obj` | -->

Place each matching MTL beside its OBJ and preserve texture subdirectories relative to the MTL. Missing diffuse images use material colors.

## Configure

Edit [config/simulation.yaml](config/simulation.yaml) to select a run. Relative paths resolve from the YAML file's directory. Explicit CLI options override the YAML settings.

| Section | Settings |
| --- | --- |
| `simulation` | `duration` in seconds, `real_time`, `csv`, `logging_file` |
| `initial_pose` | For flat roads, omit or use `null` for FMU defaults. Use `x`, `y` in meters and `yaw` in radians for an explicit pose. Use `reference_index` for a zero-based track point with yaw. |
| `scenario` | `track_file` and optional `yaw_unit` (`rad` or `deg`) |
| `model` | `model_file` selects the complete vehicle profile. |
| `controller` | `mode` (`local` or `remote`), `period` in seconds, `endpoint`, `startup_timeout` in seconds (default 30), `connection_timeout_ms`, `response_timeout_ms`, and separate `lateral` and `longitudinal` settings |
| `controller.lateral` | `type: pure_pursuit` and `lookahead_distance` in meters |
| `controller.longitudinal` | `type: proportional`, `target_speed` in m/s, `kp_throttle` and `kp_brake` |
| `controller.gear_controller` | `enabled`, `n_gears`, RPM thresholds `rpm_up` and `rpm_down`, and `min_shift_time` in simulation seconds |
| `opponents` | Initial activation and vehicle list for kinematic ghosts. |
| `collision` | Wall and opponent contact settings. |
| `gui.view_mode` | `"2D"` (default) or `"3D"`. Ego and opponents share this mesh. Set `gui.show_collision_box` to display collision outlines. |
| `audio.enabled` | Initial **Engine sound** checkbox state (default `false`). |
| `telemetry` | `enabled`, `endpoint`, optional `control_bind_endpoint` and `control_connect_endpoint` |
| `gui` | `refresh_rate` in Hz, `history_size` in received samples |

<!-- | `gui.road_wireframe` | Overlay dark triangle edges on a visible CRG surface. Defaults to `false` and has no effect with `road_color: none`. | -->
<!-- | `gui.road_color` | [3D CRG surface](docs/crg-visualization.md) with `standard`, `absolute`, `relative` or `residual` coloring. Select `none` to show the projected lines and walls without the road mesh. Residual mode highlights local height differences on a linear white–grey–black scale (default ±30 mm). Default mesh spacing is 0.60 m along the road and 0.10 m across it. | -->

The controller and acquisition periods both default to 20 ms. Controller communication and telemetry use separate loopback TCP endpoints on ports 5555 and 5556.

Edit [config/logging.yaml](config/logging.yaml) to set `sample_period` in seconds and change the ordered `signals` mapping from internal names to CSV headers. Comment out entries with `#` to disable columns, reorder them to move columns, and edit aliases to rename them. If omitted, `sim_time` is inserted as the first column. Aliases label values in their existing units. The CSV mask applies only to the file.

In [config/simulation.yaml](config/simulation.yaml), `collision.enabled` controls physical collisions with walls and opponents. With it disabled, the GUI still draws hard boundaries and collision input mappings are optional. With it enabled, map all three forces and all three torques to Real FMU inputs. Walls and opponents share `stiffness`, `damping`, `friction_coefficient`, `friction_velocity_epsilon` and `contact_height_offset`. `wall_thickness` applies to walls.

In `config/simulation.yaml`, set `opponents.enabled: true` to start with ghosts active. Each entry under `opponents.vehicles` defines a unique `name`, `initial_s` in meters along the reference, `speed` in meters per second along the reference, and `lateral_offset` in meters (positive to the left). Ghosts inherit the ego vehicle's collision box.

For live control, run both processes with the same simulation YAML, enable telemetry, and set `telemetry.control_bind_endpoint` (the example uses loopback port 5557). Use `telemetry.control_connect_endpoint` for a remote GUI or wildcard bind. Existing configurations can still use `opponents.control_endpoint`. The **Enable opponents** checkbox takes effect at an FMU step boundary and applies to both viewports and collision detection. Wall settings are independent.

**Reset position** reinitializes ego at standstill in first gear on the nearest reference segment, using the last valid CoM and tracking station. It uses the same GUI control endpoint as the opponent checkbox and is available with or without opponents. Simulation time and opponent motion are preserved. If the simulator stops with an FMI error during driving, use the button to retry reinitialization and resume.

## Engine sound

Install the optional audio backend with `python -m pip install -e ".[gui,audio]"`. On Linux, provide the PortAudio runtime (e.g. `libportaudio2`). Start the dashboard with the same configuration as the simulator and telemetry enabled. Toggle **Engine sound** in either viewport, or set `audio.enabled: true` in the simulation YAML to start with sound.

The A2RL profile uses the following section in its local `model.yaml`.

```yaml
audio:
  engine_path: assets/427073__dannaye__exhaust.wav
  reference_rpm: 1000
  volume: 0.3
```

The PCM WAV path resolves from the profile directory. Set `reference_rpm` to the speed at which the recording plays at its original pitch (positive, default 1000). The recording has no RPM tag, so this is an estimate. Volume is a linear gain from 0 to 1 (default 0.3). Leave out the entire section for a silent model such as the educational profile. A missing file, backend or output device disables sound for that session and logs a warning. The headless simulator needs no audio installation.

## Run

Select `controller.mode: local` to run the built-in controller in the simulator process. Run the GUI and simulator in separate terminals from the repository root. If the GUI does not work properly in the VS Code integrated terminal, use a standard system terminal.

```sh
# GUI terminal
source .venv/bin/activate
python run_gui.py --config config/simulation.yaml

# Simulator terminal
source .venv/bin/activate
python run_simulator.py --config config/simulation.yaml
```

The dashboard provides three visualization modes:

- Track Overview: displays the entire track.
- Follow Vehicle: centers the view on the vehicle while maintaining global orientation.
- Ego-centric: centers the view on the vehicle and rotates the track according to its heading.

Reset View restores the full track.


The simulator runs in real time by default. Set `simulation.real_time: false` in YAML for unpaced runs by default. Explicit `--no-real-time` and `--real-time` CLI flags override the YAML.

For headless operation, run the simulator with telemetry disabled:

```sh
python run_simulator.py --config config/simulation.yaml --no-telemetry
```

To run headless as fast as the FMU and controller allow:

```sh
python run_simulator.py --config config/simulation.yaml --no-telemetry --no-real-time
```

Use `--telemetry` to enable dashboard updates if publishing is disabled in YAML. Use `--csv results/run.csv` to choose an output path after creating the ignored `results/` directory.

## Plot CSV logs

```sh
python -m pip install -e ".[plot]"
python plotter.py simulation_results.csv
```

See the [plotter guide](docs/plotter.md) for the expected CSV headers, figures, and timestep reference option.

## External controller

External controllers are developed in the separate [autonomous-driving-unimore-controller](https://github.com/nicmusiu/autonomous-driving-unimore-controller) repository. Set `controller.mode: remote` in `config/simulation.yaml` and ensure that the communication endpoints match.
The simulator and controller have independent configuration files and vehicle parameters. 

From the controller repository, activate the simulator's Python environment and run:

```sh
source (path-to-autonomous-driving-unimore-sim)/.venv/bin/activate
python main.py
```

Launch the simulator and, optionally, the GUI using the commands in the Run section.

The simulator and external controller can start in either order, subject to `controller.startup_timeout` (30 seconds by default). In remote mode, the FMU is initialized at time zero and remains paused until the first valid controller command is received. The GUI can display the initial state during this wait. CSV logging begins when the simulation starts. Press Ctrl+C to cancel the wait.

See the controller repository for algorithm configuration and development instructions.

## Test

```sh
QT_QPA_PLATFORM=offscreen python -B -m unittest discover -s tests -v
```

CI runs the tests with synthetic fixtures and ZeroMQ loopback. Optional checks skip when their local dependencies or the proprietary FMU are unavailable.
