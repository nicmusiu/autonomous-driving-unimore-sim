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

In a second terminal, launch the simulator.

```sh
mkdir -p results
python run_simulator.py --csv results/remote.csv
```

The default controller endpoint is `tcp://127.0.0.1:5555`. Pass the same `--endpoint` to both scripts if you change the loopback port. The simulator accepts `--connection-timeout-ms` and `--response-timeout-ms`, each defaulting to 2000 ms. A failed request aborts the simulation and exits with an error. The remote entry point writes CSV and prints timing statistics without opening plot windows.

The local and remote benchmarks use the same initial conditions and constant commands. Compare the vehicle signals and timestamps when checking trajectory equivalence. The `tat_ms` and FMU `CPUtime` columns are timing measurements and can vary between runs.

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

## Run the tests

```sh
python -B -m unittest discover -s tests -v
```

The 26 tests cover command generation, typed FMI access and cleanup with mocks, multirate scheduling and state timing, JSON messages, controller timeouts, and telemetry with and without subscribers. The loopback tests use the installed ZeroMQ dependency. The suite runs without the vehicle archive or Dymola and Claytex licenses. Run the benchmarks above to exercise the actual FMU.
