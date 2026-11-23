# Unimore FMU Vehicle Simulation

A Python framework for running a vehicle model exported as a Functional Mock-up Unit (FMU). It steps the model with FMPy, runs command generators at a separate simulation rate, and records vehicle signals and execution timing.

## Implemented at this milestone

- FMI 2.0 Co-Simulation with typed variable access and batched reads.
- Fixed-step simulation with a configurable controller period and zero-order command hold.
- Local constant and sinusoidal steering command generators. The benchmark uses constant full throttle, zero braking, and zero steering.
- Synchronous ZeroMQ controller requests over TCP and optional best-effort telemetry on a separate TCP endpoint.
- CSV benchmark output, separate FMU step and simulation loop timing, and two Matplotlib figures in the local entry point.

## Installation

The milestone was verified with Python 3.12 on Linux. Supply an authorized, platform-compatible copy of `SportsCarUnimore.fmu` at the repository root. The archive is managed separately from Git. The mock and loopback tests can run without it.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
```

[`pyproject.toml`](pyproject.toml) pins the four direct runtime dependencies used by the benchmark and ZeroMQ entry points. The `dev` extra currently adds no packages because testing uses the Python standard library. Transitive dependencies are resolved by pip.

## Run

| Entry point | Purpose |
| --- | --- |
| `python main.py` | Run the local benchmark, write `simulation_results.csv` in the working directory, and display plots. |
| `python run_controller.py` | Host the constant command generator on `tcp://127.0.0.1:5555` by default. |
| `python run_simulator.py` | Run the same benchmark with a remote controller and write CSV output. |
| `python run_telemetry.py` | Print telemetry from `tcp://127.0.0.1:5556` by default. Publishing is enabled separately on the simulator. |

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
| [`tests/`](tests/) | Controller, wrapper, scheduler, and communication tests |
| [`docs/`](docs/) | [Architecture](docs/architecture.md), [getting started](docs/getting_started.md), and [FMU integration](docs/fmu_integration.md) |

## Milestone scope

This repository currently implements fixed-grid simulation with a single vehicle FMU, a command generator, and optional remote control and telemetry. Real-time pacing, a live GUI, and FMI Model Exchange or FMI 3.0 support are outside this milestone. No implementation timetable is specified for those items.
