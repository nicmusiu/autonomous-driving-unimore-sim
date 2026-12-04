# Architecture

- `configuration.py` parses the shared YAML and resolves asset paths. The controller loads the model and track at startup. The simulator loads the track for reference initialization and shares that instance with the local controller if needed. The GUI loads track geometry once for display.
- `simulator/vehicle_run.py` owns vehicle-specific FMI variable mappings, CSV output and run timing summaries. `simulator/fmu_wrapper.py` owns FMI 2.0 Co-Simulation initialization, typed batched access, stepping and resource cleanup.
- `simulator/simulation_engine.py` schedules controller updates and acquisition using integer communication step counts. It reads feedback and computes commands at controller boundaries before the next FMU step. It holds each command until the next update. The simulator launcher enables pacing by default. Pacing sleeps to absolute wall-clock deadlines and runs immediately after overruns. Use `--no-real-time` for unpaced execution.
- `controllers/pure_pursuit.py` computes steering from the rear axle position, chassis yaw and forward track geometry. `controllers/longitudinal.py` computes mutually exclusive throttle and brake from chassis longitudinal speed. `CombinedController` in `controllers/factory.py` assembles the full `VehicleCommand`.
- A local controller runs in process. A remote controller implements the same interface using synchronous JSON REQ/REP with timeouts. Telemetry is a separate best-effort JSON PUB/SUB stream. Missing telemetry is normal and cannot delay the simulation.
- Remote startup uses a separate monotonic deadline (`controller.startup_timeout`, 30 seconds by default). The engine reads an initial snapshot with the configured FMU defaults and republishes it through telemetry while waiting so late GUI subscribers can see it. Models using the legacy input mapping receive zero pedal and steering commands before that snapshot. Startup publication bypasses CSV. The accepted reply is applied at the initial control deadline, and the active simulation and pacing clocks start there. Startup keeps one outstanding REQ. An invalid reply can be retried after it has been consumed. Once running, the existing per-exchange timeouts and fail-fast behavior apply.
- `visualization/` renders telemetry and static track geometry. It displays speed, RPM, gear, body dynamics and driver inputs with bounded CoM trajectory history. Track Overview, Follow Vehicle, Ego-centric and Reset View affect only the camera. Ego-centric uses one rigid transform on the existing plot items, with right and forward distances relative to the vehicle.

The optional `gui.view_mode: "3D"` uses a PyQtGraph OpenGL viewport with the same telemetry panels and refresh rate. It caches the track lines at world Z = 0 and draws each wall footprint as a 1 m high wireframe for display. The CoM trail uses the same bounded telemetry history as the 2D trail and breaks at simulation-time resets or missing coordinates. Follow Vehicle retains the user's orbit and pan offset as the vehicle moves. Ego-centric centers on the CoM and keeps the mouse azimuth relative to vehicle yaw. Camera elevation and zoom stay under mouse control.

The simulator publishes optional 3D pose channels through telemetry's `additional_signals` when the FMU exports them. These carry the total CoM's Z position and a row-major body-to-world rotation matrix obtained by transposing the FMU's chassis matrix. The 3D viewport places the cuboid from the total CoM pose. It uses the model's collision-box dimensions and XY center offsets when present. Its bottom is at the model's chassis-origin height relative to the CoM, and `gui.vehicle_height` sets its height. The 3D viewport waits for a complete pose. Existing 2D and controller clients continue to use their existing telemetry and control fields.

## Extending controllers

A lateral controller implements `compute(sim_time, vehicle_state)` and returns a steering-wheel angle in radians or `None` if no valid target exists. A longitudinal controller implements `compute(vx)`, where `vx` is in m/s, and returns normalized `(throttle, brake)`. The combined controller sets steering and both pedals to zero when lateral returns `None`. A valid zero-angle result still uses longitudinal control.

The optional `controller.gear_controller` selects first gear on its first update and after a reset. It converts engine speed from rad/s to RPM and requests one gear above the reported gear when RPM exceeds `rpm_up`, or one gear below when RPM falls below `rpm_down`. It holds each request between shifts and measures `min_shift_time` against simulation time between requests. The gear command is independent of pedal control. Models with a gear command binding apply it to the FMU. The controller omits gear when the strategy is disabled, which is the default when the section is absent.

To add an implementation, give it a YAML type under `controller.lateral` or `controller.longitudinal`, add its settings and validation in `configuration.py`, and add a construction branch for that type in `make_controller()`. The same factory serves both local and remote execution. A future integrated controller can implement `BaseController.compute(sim_time, vehicle_state)` and return the full `VehicleCommand` directly from a factory branch.

## Asset formats

The simulator uses FMI 2.0 Co-Simulation. Vehicle feedback is mapped in `simulator/vehicle_run.py`, which accepts both `controlBus.*` and `vehicle.controlBus.*` for engine speed, gear and wheel speeds. The wrapper resolves value references from metadata. It supports Real, Integer, Enumeration and Boolean reads. The optional planar pose is assigned after setup and before entering initialization mode.

Set `model.model_file` in the simulation YAML to the vehicle model for the selected archive. Its optional `fmu_inputs` mapping uses exact FMI variable names as keys. Each entry declares `type` (`Real` or `Integer`) and `default`. For a vector, use the base name, a positive `size`, and a default list of that length. The loader expands the vector into FMI 2.0 scalar names indexed from 1. You can also configure an exact indexed name as a scalar. The wrapper checks every configured name, input causality and type before FMU extraction, then writes defaults by type in initialization mode.

An optional `command` binds a port to `steering`, `throttle`, `brake`, or `gear` from `VehicleCommand`. The four-brake export binds all four brake ports to the same normalized brake command. Gear is optional for local and remote controllers. When a command omits gear, the port keeps its current value, starting from the configured default of 1 in the example. The example initializes wake distances to 1000 and collision forces and torques to zero. Ports without command bindings keep their defaults until another module writes to them. A model without `fmu_inputs` uses the legacy `steering`, `throttle`, and single `brake` mapping and the FMU's own initialization values.

`scenarios.load_track` reads ordered global XY geometry. Required arrays are `X`, `Y`, `Xl`, `Yl`, `Xr` and `Yr`. Boundary lengths can differ from the reference count. Optional fields include `name`, `Yaw`, `S` and `ds`. The loader preserves duplicate endpoints and can optionally select a speed profile for standalone use, with explicit units when needed. The controller uses a constant target speed. This synthetic track illustrates the geometry format:

```json
{"X":[0,10],"Y":[0,0],"Yaw":[0,0],"Xl":[0,10],"Yl":[2,2],"Xr":[0,10],"Yr":[-2,-2]}
```

`models.load_model` reads immutable SI parameters for geometry, mass properties, chassis-local reference points, steering and tires. Steering wheel command equals steering ratio times equivalent road-wheel angle before the configured command limits are applied. The synthetic example includes the input mapping for the four-brake export. [Example model configuration](../config/models/example/model.yaml)

## Coordinate conventions and limitations

Chassis axes are +X forward, +Y left and +Z up. Velocity feedback uses the vehicle export's local velocity sensor. The sensor in the four-brake collision export is mounted near the vehicle CoM. The rear axle midpoint is measured from the rear wheel centers. The dashboard shows total center of mass and its trajectory. That point has a physical offset from the chassis origin.

The SVG car is anchored at the CoM and scaled by the configured wheelbase and mean axle track width. Its bodywork and overhangs are illustrative. When no model is configured, the GUI uses illustrative dimensions. If heading is unavailable, the car is hidden and the ego-centric view holds its last valid pose.

Reference initialization places the chassis origin at the selected track point with its stored yaw. The existing mapping from XY and yaw to road-relative FMI parameters assumes the current flat, ground-aligned road and a shared global reference frame. An arbitrary road can require a different mapping. Track geometry is displayed directly in the same XY frame with equal axis scaling.

Keep proprietary archives, original tracks and private model files local. Git ignore rules and packaging exclusions protect these assets. Use synthetic values in code, tests and documentation.

## Standalone collision engine

`collision_engine.RectangleBody` describes an oriented box with its length and width in meters, a global CoM position and velocity, and counterclockwise yaw and yaw rate in radians and radians per second. Its optional `center_offset` points from the CoM to the geometric center in body axes (+X forward, +Y left). Zero velocity and yaw rate describe a static obstacle.

`detect_contact(a, b)` returns the SAT normal, minimum separating distance and area centroid of the intersection. Edge and corner touches have zero contact area. If several directions share the minimum separating distance, the first SAT axis attaining that distance wins. The normal points in the direction of B's reaction force.

`resolve_collision` returns global forces in newtons and moments about each CoM in newton-meters. At the intersection centroid, it uses both linear and angular motion to compute the contact velocity of B relative to A. The normal force follows the MATLAB law `max(0, stiffness * penetration - damping * normal_speed)`. Sliding friction adds `-friction_coefficient * normal_force * tanh(tangential_speed / friction_velocity_epsilon)` along the tangent `(-normal_y, normal_x)` on B, with the opposite force on A. The moment about each CoM uses the total contact force. The velocity regularization is in m/s. A friction coefficient of zero gives the normal-only response.

## Static collision walls

When `collision.enabled` is set, the simulator and GUI each build a `CollisionWalls` index once at startup for their own process, using only the track's ordered `Xr` and `Yr` coordinates. Each nonzero segment produces one rectangle whose inner face lies along the boundary and whose thickness extends to the right of traversal. The circuit closes from the last point to the first, with a repeated closing point used only once. At left turns the rectangles extend along their tangents to meet at the outside corner. Right-turn rectangles already overlap. The original points and segment order are preserved.

The index caches wall rectangles, their polygons, and their axis-aligned bounds in a 5 m grid. `nearby(vehicle)` returns overlapping broad-phase candidates and `resolve(vehicle)` uses SAT and the configured normal and friction parameters for individual vehicle-to-wall contacts. Wall polygons are rendered as one grey graphics item that follows the camera. Enable `gui.show_collision_box` to display the vehicle rectangle. Both processes use the model's `collision_box` length, width and optional CoM-relative `offset_x` and `offset_y`.

The simulator evaluates wall contacts at every FMU communication point before `doStep`, sharing reads with the controller and acquisition when their deadlines coincide. The vehicle adapter uses the total vehicle CoM position and chassis heading for the rectangle. It rotates the FMU velocity sensor's local linear and angular velocities into world axes, then uses rigid-body transport from the sensor origin to the total CoM. The adapter writes world-frame `collisionForces[1:3]` and `collisionTorques[1:3]` to the FMU. It writes zeros when contact ends or collision response is disabled. A model without collision ports follows the legacy step path. Additional CSV signals that read FMU input ports retain their pre-write sampling order.

The adapter averages world force and CoM moment over wall contacts with positive normal force before translating the moment to the actuator. The configured `collision.contact_height_offset` is measured in meters along world Z from the vehicle CoM. With horizontal contact forces, the offset contributes `Mx = -offset * Fy` and `My = offset * Fx` about the CoM. An offset of zero gives the yaw-only CoM moment. The actuator still receives the full moment translated by the three-dimensional CoM-to-actuator separation. Overlaps with zero normal force leave the average unchanged. The mean can change abruptly when a contact enters or leaves the active set.

## Tracking errors

The simulator projects the total center of mass onto the closest segment of the reference polyline. The segment direction defines the reference heading. Positive lateral error is left of that direction, and positive heading error is counterclockwise. Heading error wraps to `[-π, π)`. The abscissa `s` is cumulative polyline length in meters from the first point. A closed polyline repeats its first point, and its abscissa wraps to zero at the seam. Zero-length segments are skipped. At junctions or crossings, the closest segment can change abruptly. Monitoring uses the center of mass, while Pure Pursuit continues to use the rear axle.

With a configured scenario, the simulator precomputes segment geometry at startup and projects once per acquisition. Telemetry includes optional `tracking_s`, `lateral_error`, and `heading_error` in meters, meters, and radians. The GUI displays heading error in degrees. Without a scenario or valid pose, the dashboard displays N/A.

## Acquisition and CSV

`simulation.logging_file` resolves relative to the simulation YAML. Its `sample_period` defines the only acquisition grid for vehicle state, applied commands, tracking, CSV and optional telemetry. The first row is at initialization. The final communication point is included when it falls on the grid. The controller retains its own period and shares the vehicle state read at coincident timestamps.

Each timestamp carries the command applied for the next step. At the final point, the sample carries the last command held by the FMU. The optional `tat_ms` diagnostic measures the single FMU step ending at the timestamp, so the initial sample leaves it blank. Genuinely unavailable values such as tracking without a scenario are also blank. No values are interpolated or filled from earlier rows.

The ordered `signals` mapping in [logging.yaml](../config/logging.yaml) lists selectable names and default aliases. Comment out a signal entry to omit it from CSV. Wheel-speed keys use the existing one-based wheel order. The available FMU diagnostics are `CPUtime` and `EventCounter`. The CSV selection leaves the telemetry payload and controller input intact.

Use `additional_signals` to map exact FMI variable names to CSV aliases. These columns follow the standard columns, in configuration order. Types and value references are checked before the run. Additional Real, Integer, Enumeration, and Boolean values are read in the same acquisition batch and published in the optional telemetry object `additional_signals`, keyed by exact FMU name. An empty section adds no fields. Comment out an entry to disable it for both outputs.

Aliases label the original values and units. In particular, the default `rpm [rad/s]` column still contains engine angular speed in radians per second. The GUI continues to display engine speed in RPM.
