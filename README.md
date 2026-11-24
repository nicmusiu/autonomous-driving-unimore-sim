# Unimore FMU Vehicle Simulation

A Python framework for running a vehicle model exported as a Functional Mock-up Unit (FMU). It steps the model with FMPy, runs command generators at a separate simulation rate, and records vehicle signals and execution timing.

## Implemented at this milestone

- FMI 2.0 Co-Simulation with typed variable access and batched reads.
- Fixed-step simulation with a configurable controller period and zero-order command hold.
- Shared JSON configuration for simulator, controller, and GUI launchers, including explicit planar and reference-index initialization for the supplied road.
- Static track loading and validation through an optional scenario configuration, with an XY dashboard overlay.
- Optional wall-clock pacing for simulations that need to run at approximately real-time speed.
- Local constant and sinusoidal steering command generators. The benchmark uses constant full throttle, zero braking, and zero steering.
- Optional fixed-lookahead Pure Pursuit with constant throttle and configured steering command bounds.
- Synchronous ZeroMQ controller requests over TCP and optional best-effort telemetry on a separate TCP endpoint.
- A read-only desktop vehicle dynamics monitor with a global XY trajectory, heading, speed and RPM plots, applied driver inputs, and sample freshness status.
- CSV benchmark output, separate FMU step and simulation loop timing, and two Matplotlib figures in the local entry point.

## Installation

The milestone was verified with Python 3.12 on Linux. Supply an authorized, platform-compatible copy of `SportsCarUnimore.fmu` at the repository root. The archive is managed separately from Git. The mock and loopback tests can run without it.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
```

[`pyproject.toml`](pyproject.toml) pins the four direct runtime dependencies used by the benchmark and ZeroMQ entry points. The `dev` extra currently adds no packages because testing uses the Python standard library. Transitive dependencies are resolved by pip.

For the optional desktop monitor, install `python -m pip install -e ".[gui]"` in the same environment. Its PySide6 and pyqtgraph dependencies are unnecessary for the benchmark or headless tests.

## Run

| Entry point | Purpose |
| --- | --- |
| `python main.py` | Run the local benchmark, write `simulation_results.csv` in the working directory, and display plots. |
| `python run_controller.py` | Host the constant command generator on `tcp://127.0.0.1:5555` by default. |
| `python run_simulator.py` | Run the same benchmark with a remote controller and write CSV output. |
| `python run_telemetry.py` | Print telemetry from `tcp://127.0.0.1:5556` by default. Publishing is enabled separately on the simulator. |
| `python run_gui.py` | Open the desktop telemetry monitor on the same telemetry endpoint. The monitor can run without access to the FMU archive. |

The benchmark simulates 10 seconds with a 1 ms FMU step and a 20 ms controller period. See [Getting started](docs/getting_started.md) for headless execution, separate-terminal instructions, and telemetry options.

## Test

```sh
python -B -m unittest discover -s tests -v
```

The suite uses the standard library's `unittest`, mocked FMU instances, and local TCP sockets. [GitHub Actions](.github/workflows/tests.yml) runs it on pushes and pull requests on Ubuntu with Python 3.12. A full vehicle benchmark also requires the FMU.

## Repository layout

| Path | Responsibility |
| --- | --- |
| [`simulator/`](simulator/) | FMU lifecycle, state sampling, and simulation scheduling |
| [`controllers/`](controllers/) | Command data and local controller implementations |
| [`communication/`](communication/) | JSON messages, remote control, and telemetry transport |
| [`visualization/`](visualization/) | Desktop dashboard and display-independent telemetry history |
| [`scenarios/`](scenarios/) | Read-only track data and a JSON loader |
| [`tests/`](tests/) | Controller, wrapper, scheduler, and communication tests |
| [`docs/`](docs/) | [Architecture](docs/architecture.md), [getting started](docs/getting_started.md), and [FMU integration](docs/fmu_integration.md) |

The optional scenario configuration supplies track geometry to the [dashboard and track diagnostic](docs/track_data.md). The simulator reads it at startup only when [reference-index initialization](docs/fmu_integration.md#optional-planar-initialization) is selected.

The standalone [vehicle geometry diagnostic](docs/vehicle_geometry_diagnostic.md) measures axle locations, reference frames, and steering response using an authorized local FMU.

## Milestone scope

This repository currently implements fixed-grid simulation with a single vehicle FMU, a command generator, optional remote control and telemetry, and a read-only desktop monitor. Simulation controls from the GUI and FMI Model Exchange or FMI 3.0 support are outside this milestone.
