from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import yaml

import run_controller
import run_gui
import run_simulator
from configuration import Configuration, PlanarPose, load_config


class ConfigurationTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.path = self.directory / "configuration.yaml"

    def write(self, values):
        self.path.write_text(yaml.safe_dump(values), encoding="utf-8")
        return self.path

    def test_omitted_values_preserve_defaults(self):
        self.assertEqual(load_config(), Configuration())
        self.assertTrue(load_config().simulation.real_time)
        self.assertEqual(load_config(self.write({})), Configuration())
        self.assertIsNone(load_config(self.write({"initial_pose": None})).initial_pose)
        self.assertEqual(load_config(self.write({"initial_pose": {}})).initial_pose, PlanarPose())

    def test_runtime_control_distinguishes_bind_and_connect_addresses(self):
        collision = self.directory / "collision.yaml"
        collision.write_text("opponents:\n  control_endpoint: tcp://127.0.0.1:5557\n")
        config = load_config(self.write({"collision_file": "collision.yaml"}))
        self.assertEqual(config.runtime_bind_endpoint(), "tcp://127.0.0.1:5557")
        self.assertEqual(config.runtime_connect_endpoint(), config.runtime_bind_endpoint())
        values = {"telemetry": {"control_bind_endpoint": "tcp://*:5557"}}
        config = load_config(self.write(values))
        self.assertEqual(config.runtime_bind_endpoint(), "tcp://*:5557")
        with self.assertRaisesRegex(ValueError, "concrete connect address"):
            config.runtime_connect_endpoint()
        values["telemetry"]["control_connect_endpoint"] = "tcp://127.0.0.1:5557"
        config = load_config(self.write(values))
        self.assertEqual(config.runtime_connect_endpoint(), "tcp://127.0.0.1:5557")

    def test_relative_paths_resolve_from_config_directory(self):
        config = load_config(self.write({"simulation": {"csv": "results/run.csv"}}))
        self.assertEqual(config.simulation.csv, self.directory / "results/run.csv")

    def test_missing_and_malformed_files(self):
        with self.assertRaisesRegex(ValueError, "Invalid configuration.*configuration.yaml"):
            load_config(self.path)
        self.path.write_text("simulation: [", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "while parsing"):
            load_config(self.path)

    def test_rejects_legacy_extension_and_unsafe_or_duplicate_yaml(self):
        legacy = self.path.with_suffix(".json")
        legacy.write_text("{}", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, r"\.yaml or \.yml"):
            load_config(legacy)
        for content, message in (
            ("simulation: !!python/object:builtins.object {}", "could not determine a constructor"),
            ("simulation:\n  duration: 10\n  duration: 20\n", "Duplicate field 'duration'"),
        ):
            with self.subTest(content=content):
                self.path.write_text(content, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, message):
                    load_config(self.path)

    def test_unknown_fields_types_ranges_and_misaligned_periods(self):
        for values, field in (
            ({"simulation": {"fmu_path": "old.fmu"}}, "simulation.fmu_path"),
            ({"model": {"model_file": "car.yaml", "crg": {}}}, "model.crg"),
            ({"gui": {"mesh_path": "old.obj"}}, "gui.mesh_path"),
            ({"gui": {"mesh_com_z": 1}}, "gui.mesh_com_z"),
            ({"gui": {"vehicle_height": 1}}, "gui.vehicle_height"),
            ({"simulaton": {}}, "config.simulaton"),
            ({"simulation": []}, "simulation"),
            ({"initial_pose": {"height": 2}}, "initial_pose.height"),
            ({"initial_pose": {"yaw": "0.5"}}, "initial_pose.yaw"),
            ({"simulation": {"real_time": 1}}, "simulation.real_time"),
            ({"simulation": {"duration": 0.0015}}, "simulation.duration"),
            ({"simulation": {"fmu_step": 0}}, "simulation.fmu_step"),
            ({"controller": {"mode": "unknown"}}, "controller.mode"),
            ({"controller": {"endpoint": "tcp://localhost"}}, "controller.endpoint"),
            ({"controller": {"period": 0.0015}}, "controller.period"),
            ({"controller": {"type": "sine"}}, "controller.type"),
            ({"controller": {"lateral": {"type": "unknown"}}}, "controller.lateral.type"),
            ({"controller": {"longitudinal": {"type": "unknown"}}}, "controller.longitudinal.type"),
            ({"simulation": {"logging_file": []}}, "simulation.logging_file"),
            ({"gui": {"refresh_rate": float("inf")}}, "gui.refresh_rate"),
            ({"gui": {"history_size": True}}, "gui.history_size"),
        ):
            with self.subTest(values=values), self.assertRaisesRegex(ValueError, field):
                load_config(self.write(values))

    def test_shared_file_is_consumed_by_all_launchers_with_cli_precedence(self):
        path = str(self.write({
            "simulation": {"duration": 0.06, "real_time": True, "csv": "configured.csv"},
            "initial_pose": {"x": 100, "y": 20, "yaw": 0.5},
            "controller": {"endpoint": "tcp://127.0.0.1:6000", "period": 0.03},
            "telemetry": {"enabled": True, "endpoint": "tcp://127.0.0.1:6001"},
            "gui": {"refresh_rate": 25, "history_size": 100},
        }))
        with (
            patch("sys.argv", ["run_controller.py", "--config", path]),
            patch("run_controller.ControllerServer") as server,
            patch("run_controller.make_controller") as factory,
            redirect_stdout(StringIO()),
        ):
            run_controller.main()
        self.assertIs(server.call_args.args[0], factory.return_value)
        self.assertEqual(server.call_args.args[1], "tcp://127.0.0.1:6000")

        with (
            patch("sys.argv", ["run_simulator.py", "--config", path, "--no-real-time", "--no-telemetry",
                               "--endpoint", "tcp://127.0.0.1:6002", "--csv", "cli.csv"]),
            patch("run_simulator.RemoteController") as remote,
            patch("run_simulator.TelemetryPublisher") as publisher,
            patch("run_simulator.run_vehicle") as benchmark,
        ):
            run_simulator.main()
        self.assertEqual(remote.call_args.args[0], "tcp://127.0.0.1:6002")
        publisher.assert_not_called()
        self.assertEqual(benchmark.call_args.args[1], Path("cli.csv"))
        self.assertIs(benchmark.call_args.kwargs["real_time"], False)
        self.assertEqual(benchmark.call_args.kwargs["controller_period"], 0.03)
        self.assertEqual(benchmark.call_args.kwargs["initial_pose"], PlanarPose(100, 20, 0.5))

        app = Mock(return_value=Mock(exec=Mock(return_value=0)))
        dashboard = Mock()
        with (
            patch("sys.argv", ["run_gui.py", "--config", path, "--history-size", "7"]),
            patch.dict("sys.modules", {
                "PySide6": SimpleNamespace(),
                "PySide6.QtWidgets": SimpleNamespace(QApplication=app),
                "visualization.dashboard": SimpleNamespace(TelemetryDashboard=dashboard),
            }),
            patch("run_gui.TelemetrySubscriber") as subscriber,
        ):
            self.assertEqual(run_gui.main(), 0)
        subscriber.assert_called_once_with("tcp://127.0.0.1:6001")
        self.assertEqual(dashboard.call_args.kwargs["refresh_rate"], 25)
        self.assertEqual(dashboard.call_args.args[1]._samples.maxlen, 7)

    def test_real_time_cli_default_and_overrides(self):
        for simulation, flags, expected in (
            ({}, [], True),
            ({}, ["--no-real-time"], False),
            ({"real_time": False}, [], False),
            ({"real_time": False}, ["--real-time"], True),
            ({"real_time": True}, ["--no-real-time"], False),
        ):
            with self.subTest(simulation=simulation, flags=flags):
                path = str(self.write({"simulation": simulation}))
                with (
                    patch("sys.argv", ["run_simulator.py", "--config", path, *flags]),
                    patch("run_simulator.RemoteController"),
                    patch("run_simulator.run_vehicle") as run,
                    redirect_stdout(StringIO()),
                ):
                    run_simulator.main()
                self.assertIs(run.call_args.kwargs["real_time"], expected)

    def test_local_mode_and_legacy_telemetry_endpoint_enable(self):
        path = str(self.write({"controller": {"mode": "local"}}))
        with (
            patch("sys.argv", ["run_simulator.py", "--config", path, "--real-time",
                               "--telemetry-endpoint", "tcp://127.0.0.1:6003"]),
            patch("run_simulator.RemoteController") as remote,
            patch("run_simulator.TelemetryPublisher") as publisher,
            patch("run_simulator.run_vehicle") as benchmark,
            patch("run_simulator.make_controller") as factory,
        ):
            run_simulator.main()
        remote.assert_not_called()
        publisher.assert_called_once_with("tcp://127.0.0.1:6003")
        self.assertIs(benchmark.call_args.args[0], factory.return_value)
        self.assertTrue(benchmark.call_args.kwargs["real_time"])
        self.assertEqual(benchmark.call_args.kwargs["logging"].sample_period, 0.02)
        self.assertIsNone(benchmark.call_args.kwargs["initial_pose"])
