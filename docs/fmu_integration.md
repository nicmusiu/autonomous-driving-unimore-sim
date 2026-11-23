# FMU integration

## Model loading

[`FMUWrapper`](../simulator/fmu_wrapper.py) uses FMPy to read `modelDescription.xml` from the archive. It checks for FMI 2.0 Co-Simulation and builds a lookup from variable names to metadata, including FMI value references and types.

Initialization extracts the archive into a temporary directory, creates an FMPy `FMU2Slave` with the model GUID and Co-Simulation model identifier, instantiates it, sets up the experiment, and enters and exits initialization mode. The engine closes the wrapper after the run or following an exception. The wrapper terminates an initialized instance, frees the native instance, and removes the extraction directory.

The benchmark expects `SportsCarUnimore.fmu` beside [`main.py`](../main.py). The archive inspected for this milestone identifies its internal model as `SportsCarUnimore_Test2`, was exported by Dymola 2024x, and contains Linux and Windows 64-bit binaries. The benchmark was verified on Linux. Use an authorized copy and confirm platform and runtime requirements for your export.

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
| Engine speed | `controlBus.engineBus.speed` | Real, interpreted as rad/s by the benchmark |
| Current gear | `controlBus.transmissionControlBus.currentGear` | Integer, gear index |
| Wheel angular velocities | `controlBus.wheel_1.hubData.w` through `controlBus.wheel_4.hubData.w` | Real, interpreted as rad/s by the benchmark |
| FMU CPU time | `CPUtime` | Real, declared in seconds by the inspected archive |
| FMU event count | `EventCounter` | Real, event counter |

`VehicleState.sim_time` comes from the engine's communication grid. The CSV uses post-step simulation time, measured `tat_ms`, and the raw FMU values with the mapped variable names as column headers. The plots convert longitudinal velocity to km/h and engine speed to RPM. The current CPU time plot label says milliseconds, but the plotted FMU values are passed through without conversion. Use the FMU metadata when interpreting that column.

For a different FMI 2.0 Co-Simulation archive, check the available native binaries, signal types, names, and units. Supply the appropriate `state_variables` and `output_names` to `SimulationEngine`. The engine currently writes the fixed command names `throttle`, `brake`, and `steering`, so an alternate archive must expose those inputs to work with the engine as implemented.
