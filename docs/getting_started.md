# Getting started

Run these commands from the repository root. They use a POSIX shell and Python 3.12, as in the verified Linux environment.

## Set up Python and the vehicle model

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
```

The editable install uses the versions declared in [`pyproject.toml`](../pyproject.toml) and lets you run the existing scripts directly from the checkout. The `dev` extra adds no third-party test libraries because the suite uses `unittest`. Activate the same environment in each terminal used below.

Obtain the authorized vehicle archive from the project maintainers and place it at `./SportsCarUnimore.fmu`. The scripts resolve the archive relative to `main.py`. The archive must contain a native binary compatible with the host. See [FMU integration](fmu_integration.md) for the expected model interface.

## Run the local benchmark

```sh
python main.py
```

The benchmark steps the FMU 10,000 times over 10 simulated seconds, with a 1 ms FMU step and a 20 ms controller period. The constant controller applies full throttle, zero brake, and zero steering. The script writes `simulation_results.csv` in the current working directory and displays separate timing and vehicle-signal figures.

On a machine without a display, run `MPLBACKEND=Agg python main.py`. This still writes the CSV and constructs the figures in memory. The headless backend may warn when the script tries to display them. Figure image export is outside the current entry point.

## Run the remote benchmark

In the first terminal, start the controller server and wait for its listening message.

```sh
python run_controller.py
```

The default is `--controller constant`, which applies full throttle, zero brake, and zero steering. Run `python run_controller.py --controller sine` to use throttle 0.4, zero brake, and sinusoidal steering-wheel angle with a 2.0 rad amplitude and a 0.1 Hz frequency. Phase and offset are zero. The CLI regression test now matches these existing sine settings.

In a second terminal, launch the simulator.

```sh
mkdir -p results
python run_simulator.py --csv results/remote.csv
```

The default controller endpoint is `tcp://127.0.0.1:5555`. Pass the same `--endpoint` to both scripts if you change the loopback port. The simulator accepts `--connection-timeout-ms` and `--response-timeout-ms`, each defaulting to 2000 ms. A failed request aborts the simulation and exits with an error. The remote entry point writes CSV and prints timing statistics without opening plot windows.

With the default controller, the local and remote benchmarks use the same initial conditions and constant commands. Compare the vehicle signals and timestamps when checking trajectory equivalence. The `tat_ms` and FMU `CPUtime` columns are timing measurements and can vary between runs.

Add `--real-time` to pace the remote benchmark. A 10-second run takes about 10 seconds if the FMU and controller can keep up. The engine continues immediately after an overrun and still executes every FMU step. In Python, pass `real_time=True` to `SimulationEngine` or `main.run_benchmark()` to pace a local run. Both interfaces run as fast as possible by default.

## Subscribe to telemetry

With the controller server still running, start the subscriber in a third terminal.

```sh
python run_telemetry.py
```

Run the simulator with telemetry enabled in the second terminal.

```sh
python run_simulator.py --csv results/remote_telemetry.csv \
  --telemetry-endpoint tcp://127.0.0.1:5556 --telemetry-period 0.020
```

The subscriber prints simulation time, longitudinal speed, engine speed, and gear. Telemetry uses a separate port from controller traffic. The period is in simulation seconds and must be a positive integer multiple of 0.001 s for this benchmark. Start the subscriber before the simulator to improve the chance of seeing early samples. PUB/SUB delivery is best-effort, and subscribers can miss samples during startup or under load.

The controller server and telemetry subscriber stay open after the run. Use Ctrl+C to stop them. Both channels use plain TCP and default to loopback addresses.

## Monitor telemetry on the desktop

```sh
python -m pip install -e ".[gui]"
python run_gui.py
```

Run the simulator with telemetry enabled as shown above. The dashboard subscribes to `tcp://127.0.0.1:5556` by default. Use `--endpoint tcp://127.0.0.1:5557` if the simulator publishes on port 5557.

The Vehicle Dynamics Monitor shows a global XY trajectory and a vehicle marker anchored at the center of mass, plus position and heading readouts. It displays the latest speed, engine RPM, gear, wheel speeds, lateral velocity, yaw rate, and accelerations, with speed and RPM plotted against simulation time. A read-only driver panel shows the throttle and brake percentages and the applied steering-wheel angle. It refreshes at approximately 30 FPS and retains up to 2,000 received samples by default. Use `--history-size` to change the limit and `--stale-after` to change the freshness threshold in wall-clock seconds from its default of 1.0. Run the simulator with `--real-time` to watch a 10-second run at approximately wall-clock speed.

You can open the monitor before or after the simulator. It shows **Waiting for telemetry** until it receives a sample, **Receiving telemetry** while samples are recent, and **No recent telemetry** after the freshness threshold. The last values and plots remain visible when old. The status indicates sample age only. A late subscriber has no replay of earlier samples, and a finished or paused simulation can also produce no recent telemetry.

For a headless launch check on Linux, use `QT_QPA_PLATFORM=offscreen python run_gui.py`. Offscreen mode runs the event loop without displaying a desktop window.

To display static track boundaries and the reference trajectory, use the [scenario configuration and view controls](track_data.md#view-a-track-in-the-dashboard).

## Use one JSON file for all launchers

In separate terminals, run the controller, the GUI if desired, and then the simulator.

```sh
python run_controller.py --config config/default.json
python run_gui.py --config config/default.json
python run_simulator.py --config config/default.json
```

The [example configuration](../config/default.json) preserves the default run settings. Telemetry is disabled by default. Set `telemetry.enabled` to `true` or pass `--telemetry` to the simulator to feed the GUI. With `controller.mode` set to `local`, the simulator constructs the selected controller itself and the separate controller process is optional.

Explicit CLI options take precedence over JSON, followed by built-in defaults. With no `--config`, the launchers use the built-in defaults. `--real-time` and `--no-real-time` explicitly control pacing. `--telemetry` and `--no-telemetry` explicitly control publishing. Supplying the existing `--telemetry-endpoint` flag also enables publishing unless `--no-telemetry` is supplied. JSON paths are resolved relative to the JSON file. A relative CLI `--csv` path is relative to the working directory.

| Section | Fields and defaults |
| --- | --- |
| `simulation` | `fmu_path` defaults to `SportsCarUnimore.fmu` beside the simulator code. `duration` defaults to 10 s, `fmu_step` to 0.001 s, `real_time` to false, and `csv` to `simulation_results.csv` in the working directory. |
| `initial_pose` | Omit or set to `null` for FMU defaults. For an explicit pose, use `x` and `y` in metres and `yaw` in radians, with omitted components defaulting to zero. To select a stored trajectory point, use `reference_index` by itself with a configured scenario. |
| `controller` | `type` accepts `constant` (default), `sine`, or `pure_pursuit`. `mode` defaults to `remote`, `period` to 0.020 s, `endpoint` to `tcp://127.0.0.1:5555`, and `connection_timeout_ms` and `response_timeout_ms` to 2000 each. |
| `controller.constant` | `throttle` defaults to 1.0, `brake` to 0.0, and `steering` to 0 rad. |
| `controller.sine` | `throttle` defaults to 0.4, `brake` to 0.0, `amplitude` to 2.0 rad, `frequency` to 0.1 Hz, and `phase` and `offset` to 0 rad. |
| `controller.pure_pursuit` | Fixed `lookahead_distance` defaults to 8.0 m and constant `throttle` to 0.16. Brake is zero. Requires a configured model and scenario. |
| `telemetry` | `enabled` defaults to false, `period` to 0.020 s, and `endpoint` to `tcp://127.0.0.1:5556`. The GUI subscribes to the address independently of publisher enablement. |
| `gui` | `refresh_rate` defaults to 30 Hz, `history_size` to 2000 samples, and `stale_after` to 1 wall-clock second. |
| `scenario` | Optional `track_file` path, `speed_profile` key for the track diagnostic, and `yaw_unit` hint for simulator reference initialization. Paths are relative to the configuration file. |
| `model` | Optional `model_file` path to static vehicle parameters, resolved relative to the configuration file. |

The simulator checks that the duration, controller period, and enabled telemetry period are positive integer multiples of the FMU step. Unknown fields and invalid types are reported by name. The controller server uses the controller selection and listen endpoint. The GUI uses the telemetry endpoint and display settings. See [FMU integration](fmu_integration.md#optional-planar-initialization) for the pose convention.

## Static vehicle model configuration

Set `"model": {"model_file": "models/example/model.json"}` in your own `config/my_run.json` to select the [fictional example model](../config/models/example/model.json). Omit `model` or set it to `null` when no static model is needed. The shared loader resolves the path, and a module that needs the parameters explicitly loads them once.

```python
from configuration import load_config
from models import ModelData, load_model

settings = load_config("config/my_run.json")
if settings.model is not None:
    model: ModelData = load_model(settings.model.model_file)
    wheelbase_m = model.geometry.wheelbase
    rear_axle_xyz_m = model.reference_points.rear_axle
```

A model file contains `name`, `geometry`, `mass_properties`, `reference_points`, `steering`, and `tires`. All fields in the example are required. Lengths and XYZ points are in metres, mass is in kg, and `Izz` is yaw inertia about the total center of mass resolved in chassis axes, in kg·m². Reference points use chassis-local +X forward, +Y left, and +Z up. Axle positions, wheelbase, and track widths may be nominal, while the CoM and its longitudinal axle distances can come from the initialized geometry. The loader checks longitudinal consistency to **1 mm** and preserves the supplied values.

The dimensionless steering ratio multiplies equivalent road-wheel angle to produce the steering-wheel command in radians. Positive commands give positive equivalent road-wheel angles. `command_min` and `command_max` are manually configured operating bounds. FMI metadata and mechanical limits are separate. The tire radius is the unloaded radius.

Model data describes the vehicle for consumers such as Pure Pursuit. It does not set FMU parameters. Keep the proprietary model file local and ignored by Git.

## Run Pure Pursuit with the dashboard

The [Marzaglia Pure Pursuit example](../config/marzaglia_pure_pursuit.json) uses the local model and track assets. With the GUI extra installed, start these processes in separate terminals:

```sh
python run_controller.py --config config/marzaglia_pure_pursuit.json
python run_gui.py --config config/marzaglia_pure_pursuit.json
python run_simulator.py --config config/marzaglia_pure_pursuit.json --real-time
```

Telemetry is enabled in this example. To use an in-process controller, set `controller.mode` to `local` and omit the controller server. The configured track and model are loaded once in the process hosting Pure Pursuit. A local simulator reuses the track already loaded for reference initialization.

Steering uses the measured rear axle midpoint and chassis yaw. The target search starts at the nearest waypoint, proceeds in track order, and uses a forward lookahead-circle intersection when available. Coincident endpoints mark a closed loop. On a short open track, the controller can use the last forward point. If no usable forward target exists, it requests zero throttle, brake, and steering. Pure Pursuit clips steering to the model's manually configured bounds. Tight turns may therefore be untrackable with the current bounds.

For optional proportional speed control, use [`config/marzaglia_proportional_speed.json`](../config/marzaglia_proportional_speed.json) in all three commands. The example sets `controller.pure_pursuit.speed_control` to a target of 5 m/s, a throttle gain of 0.2, and a brake gain of 0.1. It uses chassis-origin longitudinal velocity and commands only one pedal at a time. Omitting the section or setting it to `null` retains constant throttle. The proportional controller can settle below target when the vehicle needs positive throttle to maintain its speed.

## Run the tests

For static track validation, use the separate [scenario example and diagnostic](track_data.md#scenario-configuration-and-diagnostic). The simulator uses track data only when reference initialization is selected. The controller runs its configured command generator.

```sh
python -B -m unittest discover -s tests -v
```

The tests cover command generation, typed FMI access and cleanup with mocks, multirate scheduling and state timing, JSON messages, controller timeouts, and telemetry transport and buffering. The loopback tests use the installed ZeroMQ dependency. The suite runs without a display, the vehicle archive, or Dymola and Claytex licenses. Run the benchmarks above to exercise the actual FMU.
