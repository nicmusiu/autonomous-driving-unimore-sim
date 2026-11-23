# Architecture

The benchmark uses one vehicle FMU and one controller. The simulator owns the simulation clock, samples the model, and applies each command. Both remote control and telemetry run through adapters around that core.

## Components and dependencies

| Component | Responsibility and dependencies |
| --- | --- |
| [`simulator/fmu_wrapper.py`](../simulator/fmu_wrapper.py) | Uses FMPy to read FMI metadata, extract and initialize the FMU, resolve named variables, step the model, and release native and temporary resources. |
| [`simulator/simulation_engine.py`](../simulator/simulation_engine.py) | Coordinates `FMUWrapper` and `BaseController`. Builds `VehicleState` from a supplied signal map, schedules controller and telemetry updates, and returns NumPy arrays and loop timing in `SimulationResult`. |
| [`controllers/commands.py`](../controllers/commands.py) | Defines `BaseController.compute(sim_time, vehicle_state)`, the immutable `VehicleCommand`, and constant and sine command generators. Uses the standard library only. |
| [`communication/messages.py`](../communication/messages.py) | Serializes and validates UTF-8 JSON using the core state and command dataclasses. State messages include simulation seconds, velocity, engine speed, gear, and four wheel speeds. Successful command replies echo the request timestamp. |
| [`communication/remote_controller.py`](../communication/remote_controller.py) and [`controller_server.py`](../communication/controller_server.py) | Use a persistent ZeroMQ REQ/REP connection over TCP. The client implements `BaseController`. Connection/send and reply timeouts are bounded. Communication errors stop the run and the engine closes the FMU. |
| [`communication/telemetry_publisher.py`](../communication/telemetry_publisher.py) and [`telemetry_subscriber.py`](../communication/telemetry_subscriber.py) | Use ZeroMQ PUB/SUB over a separate TCP endpoint. The publisher sends timestamped states with bounded queues and nonblocking sends. Subscribers may miss samples while connecting or when they fall behind. |
| [`main.py`](../main.py) | Supplies vehicle-specific mappings and benchmark settings. It writes the CSV with NumPy and builds plots with Matplotlib when run as the local entry point. The remote simulator reuses the benchmark runner. |

`SimulationEngine` and `FMUWrapper` have no ZeroMQ dependency. The optional `telemetry_callback` accepts a `VehicleState` and runs on the simulation thread. The provided publisher performs JSON serialization on that thread and hands off delivery to ZeroMQ.

## Simulation timing

The engine uses integer FMU step counts. The duration, controller period, and optional telemetry period must each be a positive integer multiple of the FMU communication step, within floating-point tolerance.

1. Initialize the FMU. At the initial communication point, read the state and compute the first command.
2. At each controller boundary, read the current state and compute the new command before stepping. For a remote controller, this is where the synchronous request and reply occur. The resulting command applies immediately to the step starting at that boundary and is held until the next controller update.
3. At each telemetry boundary, pass the current state to the callback. When controller and telemetry boundaries coincide, they share one state read. Telemetry includes the initialized state and the final state when the final point aligns with its period.
4. Apply the held command at each FMU step and record the configured output signals after the step. The CSV contains post-step samples, with no initial row.

The default 10-second benchmark uses 10,000 FMU steps at 1 ms and 500 controller updates at 20 ms. Telemetry is opt-in and defaults to 20 ms when enabled through `run_simulator.py`.

The printed FMU turnaround time measures the wall-clock duration of `doStep()` only. Total loop wall time includes input writes, output reads, controller calls, and any enabled telemetry callbacks. Each reported real-time factor divides simulated duration by its corresponding measured time. Wall-clock measurements and network timeouts do not advance or pace simulation time.
