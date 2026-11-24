import json
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

import numpy as np
import yaml

import run_simulator
from configuration import PlanarPose, ReferencePose, load_config
from scenarios import load_track
from scenarios.initial_pose import resolve_initial_pose


class InitialPoseTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.config_path = self.directory / "scenario.yaml"
        self.track_path = self.directory / "center.json"
        self.geometry = {
            "X": [100, 100, 110, 100], "Y": [50, 60, 50, 50],
            "Xl": [99, 99], "Yl": [50, 60], "Xr": [101, 101], "Yr": [50, 60],
            "Yaw": [pi / 2, -pi / 4, pi, -pi / 2],
        }
        self.write_track(self.geometry)

    def write_track(self, geometry):
        self.track_path.write_text(json.dumps(geometry), encoding="utf-8")

    def write_config(self, **settings):
        self.config_path.write_text(yaml.safe_dump(settings), encoding="utf-8")
        return self.config_path

    def test_default_and_explicit_configuration(self):
        self.assertIsNone(resolve_initial_pose(load_config(self.write_config()).initial_pose))
        self.assertIsNone(resolve_initial_pose(load_config(self.write_config(initial_pose=None)).initial_pose))
        explicit = load_config(self.write_config(initial_pose={"x": 100, "yaw": 0.5})).initial_pose
        self.assertEqual(explicit, PlanarPose(100, 0, 0.5))
        self.assertIs(resolve_initial_pose(explicit), explicit)

    def test_reference_configuration_resolves_relative_path(self):
        config = load_config(self.write_config(
            initial_pose={"reference_index": 0}, scenario={"track_file": "center.json"},
        ))
        self.assertEqual(config.initial_pose, ReferencePose(0))
        self.assertEqual(config.scenario.track_file, self.track_path)

    def test_invalid_indices_and_mixed_modes(self):
        for index in (-1, 1.0, "1", True):
            with self.subTest(index=index), self.assertRaisesRegex(ValueError, "nonnegative integer"):
                load_config(self.write_config(
                    initial_pose={"reference_index": index}, scenario={"track_file": "center.json"},
                ))
        for field in ("x", "y", "yaw"):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "cannot be combined"):
                load_config(self.write_config(
                    initial_pose={"reference_index": 0, field: 0},
                    scenario={"track_file": "center.json"},
                ))

    def test_reference_requires_configured_scenario(self):
        for scenario in ({}, {"scenario": None}):
            with self.subTest(scenario=scenario), self.assertRaisesRegex(ValueError, "requires a configured scenario"):
                load_config(self.write_config(initial_pose={"reference_index": 0}, **scenario))

    def test_first_intermediate_and_duplicate_final_point_are_preserved(self):
        track = load_track(self.track_path)
        arrays = [array.copy() for array in (track.x, track.y, track.yaw)]
        for index, expected in (
            (0, PlanarPose(100, 50, pi / 2)),
            (1, PlanarPose(100, 60, -pi / 4)),
            (3, PlanarPose(100, 50, -pi / 2)),
        ):
            with self.subTest(index=index):
                self.assertEqual(resolve_initial_pose(ReferencePose(index), track), expected)
        for current, original in zip((track.x, track.y, track.yaw), arrays, strict=True):
            np.testing.assert_array_equal(current, original)
        self.assertIsNone(track.v_ref)
        with self.assertRaisesRegex(ValueError, "4 is out of range for 4"):
            resolve_initial_pose(ReferencePose(4), track)

    def test_missing_yaw_and_nonfinite_pose_fail(self):
        track = load_track(self.track_path)
        with self.assertRaisesRegex(ValueError, "Yaw array"):
            resolve_initial_pose(ReferencePose(0), replace(track, yaw=None))
        for field in ("x", "y", "yaw"):
            for invalid in (np.nan, np.inf):
                array = getattr(track, field).copy()
                array[0] = invalid
                with self.subTest(field=field, invalid=invalid), self.assertRaisesRegex(ValueError, "finite"):
                    resolve_initial_pose(ReferencePose(0), replace(track, **{field: array}))

    def start_simulator(self, **settings):
        path = self.write_config(**settings)
        with (
            patch("sys.argv", ["run_simulator.py", "--config", str(path)]),
            patch("run_simulator.load_track", wraps=load_track) as loader,
            patch("run_simulator.run_vehicle") as benchmark,
            patch("run_simulator.make_controller"),
            redirect_stdout(StringIO()) as output,
        ):
            run_simulator.main()
        return loader, benchmark, output.getvalue()

    def test_startup_loads_geometry_once_with_configured_yaw_units(self):
        self.write_track(self.geometry | {"Yaw": [90, -45, 180, -90]})
        loader, benchmark, output = self.start_simulator(
            initial_pose={"reference_index": 1},
            scenario={"track_file": "center.json", "yaw_unit": "deg"},
            controller={"mode": "local"},
        )
        loader.assert_called_once_with(self.track_path, yaw_unit="deg")
        benchmark.assert_called_once()
        self.assertEqual(benchmark.call_args.kwargs["initial_pose"], PlanarPose(100, 60, -pi / 4))
        self.assertIn("Initialization mode: reference trajectory\nReference index: 1", output)

    def test_default_and_explicit_startup_without_scenario_do_not_read_track(self):
        for fields, expected, label in (
            ({}, None, "FMU default"),
            ({"initial_pose": None}, None, "FMU default"),
            ({"initial_pose": {"x": 5}}, PlanarPose(5), "explicit pose"),
        ):
            with self.subTest(fields=fields):
                loader, benchmark, output = self.start_simulator(
                    **fields, controller={"mode": "local"},
                )
                loader.assert_not_called()
                self.assertEqual(benchmark.call_args.kwargs["initial_pose"], expected)
                self.assertIn(f"Initialization mode: {label}", output)

    def test_configured_scenario_monitors_without_publishing_or_initializing_from_track(self):
        (self.directory / "logging.yaml").write_text("sample_period: 0.01\n", encoding="utf-8")
        loader, benchmark, _ = self.start_simulator(
            scenario={"track_file": "center.json"},
            simulation={"logging_file": "logging.yaml"},
            telemetry={"enabled": False},
        )
        loader.assert_called_once()
        options = benchmark.call_args.kwargs
        self.assertIsNone(options["initial_pose"])
        self.assertIsNone(options["telemetry_callback"])
        self.assertEqual(options["logging"].sample_period, 0.01)
        self.assertTrue(callable(options["tracking_projection"]))

    def test_invalid_track_fails_before_opening_communication_or_running_fmu(self):
        for filename, yaw, message in (
            ("missing.json", self.geometry["Yaw"], "Invalid track"),
            ("center.json", None, "Yaw array"),
            ("center.json", [90, -45, 180, -90], "Yaw units"),
        ):
            with self.subTest(message=message):
                geometry = dict(self.geometry)
                if yaw is None:
                    del geometry["Yaw"]
                else:
                    geometry["Yaw"] = yaw
                self.write_track(geometry)
                path = self.write_config(
                    initial_pose={"reference_index": 0}, scenario={"track_file": filename},
                    telemetry={"enabled": True},
                )
                with (
                    patch("sys.argv", ["run_simulator.py", "--config", str(path)]),
                    patch("run_simulator.RemoteController") as remote,
                    patch("run_simulator.TelemetryPublisher") as publisher,
                    patch("run_simulator.run_vehicle") as benchmark,
                    redirect_stderr(StringIO()) as output,
                    self.assertRaises(SystemExit) as error,
                ):
                    run_simulator.main()
                self.assertEqual(error.exception.code, 1)
                self.assertIn(message, output.getvalue())
                remote.assert_not_called()
                publisher.assert_not_called()
                benchmark.assert_not_called()
