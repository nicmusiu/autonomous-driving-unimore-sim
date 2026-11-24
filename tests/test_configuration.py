import json
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import run_controller
import run_gui
import run_simulator
from configuration import Configuration, PlanarPose, load_config
from controllers import ConstantCommandGenerator, SineCommandGenerator


class ConfigurationTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.path = self.directory / "configuration.json"

    def write(self, values):
        self.path.write_text(json.dumps(values), encoding="utf-8")
        return self.path

    def test_omitted_values_preserve_defaults(self):
        self.assertEqual(load_config(), Configuration())
        self.assertEqual(load_config(self.write({})), Configuration())
        self.assertIsNone(load_config(self.write({"initial_pose": None})).initial_pose)
        self.assertEqual(load_config(self.write({"initial_pose": {}})).initial_pose, PlanarPose())

    def test_relative_paths_resolve_from_config_directory(self):
        config = load_config(self.write({"simulation": {"fmu_path": "model.fmu", "csv": "results/run.csv"}}))
        self.assertEqual(config.simulation.fmu_path, self.directory / "model.fmu")
        self.assertEqual(config.simulation.csv, self.directory / "results/run.csv")

    def test_missing_and_malformed_files(self):
        with self.assertRaisesRegex(ValueError, "Invalid configuration.*configuration.json"):
            load_config(self.path)
        self.path.write_text("{!", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Expecting property name"):
            load_config(self.path)

    def test_unknown_fields_types_ranges_and_misaligned_periods(self):
        for values, field in (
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
            ({"controller": {"sine": {"frequency": -1}}}, "controller.sine.frequency"),
            ({"telemetry": {"period": 0.0015}}, "telemetry.period"),
            ({"gui": {"refresh_rate": float("inf")}}, "gui.refresh_rate"),
            ({"gui": {"history_size": True}}, "gui.history_size"),
        ):
            with self.subTest(values=values), self.assertRaisesRegex(ValueError, field):
                load_config(self.write(values))

    def test_shared_file_is_consumed_by_all_launchers_with_cli_precedence(self):
        path = str(self.write({
            "simulation": {"duration": 0.06, "real_time": True, "csv": "json.csv"},
            "initial_pose": {"x": 100, "y": 20, "yaw": 0.5},
            "controller": {"type": "sine", "endpoint": "tcp://127.0.0.1:6000", "period": 0.03},
            "telemetry": {"enabled": True, "period": 0.01, "endpoint": "tcp://127.0.0.1:6001"},
            "gui": {"refresh_rate": 25, "history_size": 100},
        }))
        with (
            patch("sys.argv", ["run_controller.py", "--config", path]),
            patch("run_controller.ControllerServer") as server,
            redirect_stdout(StringIO()),
        ):
            run_controller.main()
        self.assertIsInstance(server.call_args.args[0], SineCommandGenerator)
        self.assertEqual(server.call_args.args[1], "tcp://127.0.0.1:6000")

        with (
            patch("sys.argv", ["run_simulator.py", "--config", path, "--no-real-time", "--no-telemetry",
                               "--endpoint", "tcp://127.0.0.1:6002", "--csv", "cli.csv"]),
            patch("run_simulator.RemoteController") as remote,
            patch("run_simulator.TelemetryPublisher") as publisher,
            patch("run_simulator.run_benchmark") as benchmark,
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

    def test_local_mode_and_legacy_telemetry_endpoint_enable(self):
        path = str(self.write({"controller": {"mode": "local"}}))
        with (
            patch("sys.argv", ["run_simulator.py", "--config", path, "--real-time",
                               "--telemetry-endpoint", "tcp://127.0.0.1:6003"]),
            patch("run_simulator.RemoteController") as remote,
            patch("run_simulator.TelemetryPublisher") as publisher,
            patch("run_simulator.run_benchmark") as benchmark,
        ):
            run_simulator.main()
        remote.assert_not_called()
        publisher.assert_called_once_with("tcp://127.0.0.1:6003")
        self.assertIsInstance(benchmark.call_args.args[0], ConstantCommandGenerator)
        self.assertTrue(benchmark.call_args.kwargs["real_time"])
        self.assertEqual(benchmark.call_args.kwargs["dt_telemetry"], 0.02)
        self.assertIsNone(benchmark.call_args.kwargs["initial_pose"])
