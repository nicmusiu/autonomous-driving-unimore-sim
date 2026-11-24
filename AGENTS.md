# Development guidelines

- Keep FMI lifecycle and typed batched access in `simulator/fmu_wrapper.py`. Keep vehicle-specific signal mappings in `simulator/vehicle_run.py`.
- Keep multirate scheduling in `SimulationEngine`. Preserve simulation-time deadlines, pre-step controller feedback, one acquisition grid for CSV and telemetry, and separate doStep and loop timing.
- Keep lateral and longitudinal control logic separate. Keep local control independent of FMPy and ZeroMQ. Keep remote exchanges synchronous, telemetry best-effort and the GUI read-only.
- Use `config/simulation.yaml` for operation. Keep vehicle models in YAML and track data in JSON. Resolve configured paths relative to the simulation YAML.
- Install test dependencies with `python -m pip install -e ".[dev]"`. Run `QT_QPA_PLATFORM=offscreen python -B -m unittest discover -s tests -v`. Use mocked FMUs, synthetic assets and loopback sockets in tests. For runtime changes compare commands, trajectories and CSV schema.
- Keep proprietary assets, local environments, bytecode and generated output out of Git. Use `results/` for local ad hoc outputs. Update the [architecture documentation](docs/architecture.md) when changing public interfaces or execution steps.
