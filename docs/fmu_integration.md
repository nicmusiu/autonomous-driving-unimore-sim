# FMU integration

## Model loading

[`FMUWrapper`](../simulator/fmu_wrapper.py) uses FMPy to read `modelDescription.xml` from the archive. It checks for FMI 2.0 Co-Simulation and builds a lookup from variable names to metadata, including FMI value references and types.

Initialization extracts the archive into a temporary directory, creates an FMPy `FMU2Slave` with the model GUID and Co-Simulation model identifier, instantiates it, sets up the experiment, and enters and exits initialization mode. The engine closes the wrapper after the run or following an exception. The wrapper terminates an initialized instance, frees the native instance, and removes the extraction directory.

The benchmark expects `SportsCarUnimore.fmu` beside [`main.py`](../main.py). The archive inspected for this milestone identifies its internal model as `SportsCarUnimore_Test2`, was exported by Dymola 2024x, and contains Linux and Windows 64-bit binaries. The benchmark was verified on Linux. Use an authorized copy and confirm platform and runtime requirements for your export.

## Optional planar initialization

Set `initial_pose` in the shared JSON file to write the following Real parameters after `setupExperiment()` and before entering initialization mode. The wrapper resolves their names through the FMU metadata and rejects unavailable or non-writable parameters.

| Config field | FMU variable | Meaning on the supplied road |
| --- | --- | --- |
| `x` | `vehicle.s_start` | Chassis origin X in metres |
| `y` | `vehicle.w_start` | Chassis origin Y in metres |
| `yaw` | `vehicle.motion.yaw_start` | Heading offset in radians, relative to the road |

The direct conversion assumes the supplied flat, ground-aligned road. Its heading is +X at the tested positions, so the yaw offset is approximately the absolute chassis yaw. Other road geometries need a road-specific coordinate mapping. Telemetry still reports total vehicle center of mass, which is offset from the chassis origin and moves relative to it with orientation. The simulator applies no center-of-mass compensation.

The simulator supports three mutually exclusive modes.

| Example | Behavior |
| --- | --- |
| `"initial_pose": null` (or omitted) | Preserve the FMU defaults and skip loading a track for initialization. |
| `"initial_pose": {"x": 10, "y": 20, "yaw": 0.5}` | Initialize the explicit pose. Omitted components default to zero. No scenario is required. |
| `"initial_pose": {"reference_index": 0}` | Load the configured scenario track once at startup and use the position and yaw at the zero-based index. |

Reference mode requires a scenario and a valid `Yaw` array. Change `reference_index` to select another stored point. A duplicated endpoint is a valid index. Leave `x`, `y`, and `yaw` out of a reference-mode object. The track loader handles yaw units before the simulator resolves the pose. When units are ambiguous, set `scenario.yaw_unit` to `"rad"` or `"deg"`. No speed profile is loaded for initialization.

Both pose modes place the **chassis origin** at the requested position. The displayed center of mass retains its physical offset. The reference point is also distinct from the rear axle. Height, roll, pitch, velocity, gear, and other FMU initial conditions remain at their model defaults.

## Kinematic reference points

The chassis origin is the nominal front-axle reference. Its global XY comes from `vehicle.motion.chassisFrame.r_0[1..2]`. The engine computes the rear axle midpoint from the global XY hub centers in `vehicle.wheel_3.wheelBus.hubData.hubFrame.r_0[1..2]` (rear-left) and `vehicle.wheel_4.wheelBus.hubData.hubFrame.r_0[1..2]` (rear-right). The rear midpoint is the intended Pure Pursuit reference. The total CoM, from `totalMass.r_cm_0[1..2]`, is the intended reference for future dynamic controllers and remains the GUI reference.

`vx` and `vy` measure velocity at the chassis origin, resolved in chassis axes with +X forward, +Y left, and +Z up. They are not transformed to the CoM. Heading and yaw rate retain the existing chassis convention.

## Supported FMI features

- FMI 2.0 **Co-Simulation** with explicit communication steps through `doStep()`. The engine uses a fixed communication step and the FMU owns its internal integration.
- Scalar **Real**, **Integer**, **Enumeration**, and **Boolean** reads and writes. Enumeration uses FMI's Integer getter and setter. Writes through `set_inputs()` require variables declared as inputs. Reads can include accessible internal variables.
- Single-variable and batched reads by name. Batch operations group compatible variables to reduce native calls. The wrapper exposes the current communication time in seconds after initialization.

The current wrapper does not expose FMI Model Exchange, FMI 3.0, string access, or FMU state serialization and rollback. Capabilities declared by a particular archive do not automatically become features of the wrapper.

## Current vehicle mapping

The generic engine accepts a `VehicleState` signal mapping. [`main.py`](../main.py) supplies the names below and also selects the benchmark CSV outputs. Wheel speeds are kept in FMU order, from wheel 1 through wheel 4.

| Purpose | FMU variable name | Type and interpretation |
| --- | --- | --- |
| Throttle input | `throttle` | Real, normalized to `[0, 1]` |
| Brake input | `brake` | Real, normalized to `[0, 1]` |
| Steering input | `steering` | Real, steering-wheel angle in radians |
| Longitudinal velocity | `vehicle.body.sensors.velocitySensor.v[1]` | Real, m/s |
| Lateral velocity | `vehicle.body.sensors.velocitySensor.v[2]` | Real, m/s |
| Global center-of-mass position | `totalMass.r_cm_0[1]`, `totalMass.r_cm_0[2]` | Real, m |
| Chassis orientation | `vehicle.motion.chassisFrame.R.T[1,1]`, `vehicle.motion.chassisFrame.R.T[1,2]` | Real, dimensionless |
| Yaw rate | `vehicle.motion.chassisFrame.R.w[3]` | Real, rad/s |
| Longitudinal and lateral acceleration | `vehicle.body.sensors.accelerationSensor.a[1]`, `vehicle.body.sensors.accelerationSensor.a[2]` | Real, m/s² |
| Engine speed | `controlBus.engineBus.speed` | Real, interpreted as rad/s by the benchmark |
| Current gear | `controlBus.transmissionControlBus.currentGear` | Integer, gear index |
| Wheel angular velocities | `controlBus.wheel_1.hubData.w` through `controlBus.wheel_4.hubData.w` | Real, interpreted as rad/s by the benchmark |
| FMU CPU time | `CPUtime` | Real, declared in seconds by the inspected archive |
| FMU event count | `EventCounter` | Real, event counter |

`VehicleState.sim_time` comes from the engine's communication grid. The CSV uses post-step simulation time, measured `tat_ms`, and the raw FMU values with the mapped variable names as column headers. The plots convert longitudinal velocity to km/h and engine speed to RPM. The current CPU time plot label says milliseconds, but the plotted FMU values are passed through without conversion. Use the FMU metadata when interpreting that column.

The chassis orientation matrix follows the Modelica MultiBody global-to-local convention. Its first row is the chassis forward axis expressed in global components. The engine calculates absolute yaw in radians as `atan2(T12, T11)`. In the monitor's global XY plane, zero yaw points along +X and positive yaw rotates counterclockwise toward +Y. A steering run verified alignment between the extracted forward direction and measured global motion. The outline is anchored at the total center of mass, which can differ from the chassis origin. Position and heading come directly from the FMU feedback, with no integration of velocities. [Modelica MultiBody library paper](https://modelica.org/events/Conference2003/papers/h37_Otter_multibody.pdf)

The extended feedback is sampled at controller or telemetry boundaries. The engine reuses same-instant post-step CSV reads where available and batches the remaining state reads. The benchmark's existing CSV columns are unchanged.

For a different FMI 2.0 Co-Simulation archive, check the available native binaries, signal types, names, and units. Supply the appropriate `state_variables` and `output_names` to `SimulationEngine`. The engine currently writes the fixed command names `throttle`, `brake`, and `steering`, so an alternate archive must expose those inputs to work with the engine as implemented.
