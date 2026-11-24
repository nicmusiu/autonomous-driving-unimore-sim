# Architecture

- `configuration.py` parses the shared JSON and resolves asset paths. The controller loads the model and track at startup. The simulator loads the track for reference initialization and shares that instance with the local controller if needed. The GUI loads track geometry once for display.
- `simulator/vehicle_run.py` owns vehicle-specific FMI variable mappings, CSV output and run timing summaries. `simulator/fmu_wrapper.py` owns FMI 2.0 Co-Simulation initialization, typed batched access, stepping and resource cleanup.
- `simulator/simulation_engine.py` schedules controller updates and telemetry using integer communication step counts. It reads feedback and computes commands at controller boundaries before the next FMU step. It holds each command until the next update. Telemetry pairs the current state with the applied command, including the new command at a controller boundary. CSV samples are post-step. Optional pacing sleeps to absolute wall-clock deadlines and runs immediately after overruns.
- `controllers/pure_pursuit.py` computes steering from the rear axle position, chassis yaw and forward track geometry. `controllers/longitudinal.py` computes mutually exclusive throttle and brake from chassis longitudinal speed. Both outputs are combined into a `VehicleCommand`.
- A local controller runs in process. A remote controller implements the same interface using synchronous JSON REQ/REP with timeouts. Telemetry is a separate best-effort JSON PUB/SUB stream. Missing telemetry is normal and cannot delay the simulation.
- `visualization/` renders telemetry and static track geometry. It displays speed, RPM, gear, body dynamics and driver inputs with bounded CoM trajectory history. Track Overview, Follow Vehicle, Ego-centric and Reset View affect only the camera. Ego-centric uses one rigid transform on the existing plot items, with right and forward distances relative to the vehicle.

## Asset formats

The FMU must support the available FMI 2.0 Co-Simulation workflow and the signal names in `simulator/vehicle_run.py`. The wrapper resolves value references from metadata. It supports Real, Integer, Enumeration and Boolean. The optional planar pose is assigned after setup and before entering initialization mode.

`scenarios.load_track` reads ordered global XY geometry. Required arrays are `X`, `Y`, `Xl`, `Yl`, `Xr` and `Yr`. Boundary lengths can differ from the reference count. Optional fields include `name`, `Yaw`, `S` and `ds`. The loader preserves duplicate endpoints and can optionally select a speed profile for standalone use, with explicit units when needed. The controller uses a constant target speed. This synthetic track illustrates the geometry format:

```json
{"X":[0,10],"Y":[0,0],"Yaw":[0,0],"Xl":[0,10],"Yl":[2,2],"Xr":[0,10],"Yr":[-2,-2]}
```

`models.load_model` reads immutable SI parameters for geometry, mass properties, chassis-local reference points, steering and tires. See the [synthetic model](../config/models/example/model.json). Steering wheel command equals steering ratio times equivalent road-wheel angle before the configured command limits are applied. These limits are operational settings. The model JSON supplies controller parameters and does not overwrite FMU physics.

## Coordinate conventions and limitations

Chassis axes are +X forward, +Y left and +Z up. Velocity feedback refers to the chassis origin, which is the nominal front axle reference. The rear axle midpoint is measured from the rear wheel centers. The dashboard shows total center of mass and its trajectory. That point has a physical offset from the chassis origin.

The SVG car is anchored at the CoM and scaled by the configured wheelbase and mean axle track width. Its bodywork and overhangs are illustrative. When no model is configured, the GUI uses illustrative dimensions. If heading is unavailable, the car is hidden and the ego-centric view holds its last valid pose.

Reference initialization places the chassis origin at the selected track point with its stored yaw. The existing mapping from XY and yaw to road-relative FMI parameters assumes the current flat, ground-aligned road and a shared global reference frame. An arbitrary road can require a different mapping. Track geometry is displayed directly in the same XY frame with equal axis scaling.

Keep proprietary archives, original tracks and private model files local. Git ignore rules and packaging exclusions protect these assets. Use synthetic values in code, tests and documentation.

## Tracking errors

The simulator projects the total center of mass onto the closest segment of the reference polyline. The segment direction defines the reference heading. Positive lateral error is left of that direction, and positive heading error is counterclockwise. Heading error wraps to `[-π, π)`. The abscissa `s` is cumulative polyline length in meters from the first point. A closed polyline repeats its first point, and its abscissa wraps to zero at the seam. Zero-length segments are skipped. At junctions or crossings, the closest segment can change abruptly. Monitoring uses the center of mass, while Pure Pursuit continues to use the rear axle.

With a configured scenario, the simulator precomputes segment geometry at startup and projects once per `telemetry.period` sample, including when publishing is disabled. Sampling starts at initialization and includes the final communication point when aligned. Telemetry adds optional `tracking_s`, `lateral_error`, and `heading_error` in meters, meters, and radians. The GUI displays heading error in degrees.

The existing post-step CSV rows and columns are preserved. The appended columns `tracking_s_m`, `lateral_error_m`, and `heading_error_rad` contain values only at aligned timestamps with valid tracking data. Other rows contain `nan`. The initial sample has no post-step CSV row. Without a scenario or valid pose, telemetry omits the tracking fields and the dashboard displays N/A.
