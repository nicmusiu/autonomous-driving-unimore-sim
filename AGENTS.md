# Development guidelines

- Keep vehicle-specific FMI signal names in the benchmark configuration. The simulation engine should consume a supplied state and output mapping.
- Keep FMI lifecycle and typed variable access in `simulator/fmu_wrapper.py`. Keep step scheduling, command hold, sampling, and timing in `simulator/simulation_engine.py`.
- Keep local controllers independent of FMPy and ZeroMQ. Implement remote control through `BaseController` and keep ZeroMQ in `communication/` and the transport entry points.
- Schedule simulation work using simulation time and integer FMU step counts. Preserve pre-step controller sampling, post-step CSV sampling, and separate `doStep()` and loop timing.
- Keep telemetry optional and best-effort. Keep controller exchanges synchronous and surface communication failures.
- Declare dependencies in `pyproject.toml` and use `python -m pip install -e ".[dev]"` in the project virtual environment.
- Use `python -B -m unittest discover -s tests -v` for regression checks. Use mocked FMUs for scheduler and wrapper tests and loopback sockets for transport tests. When changing the benchmark, compare the vehicle trajectory as well as the CSV schema.
- Keep proprietary FMU archives, Python environments, bytecode, and generated run output out of Git. Place ad hoc benchmark output under the ignored `results/` directory.
- Update the relevant [documentation](docs/) when changing public interfaces or execution steps.
