import json
from dataclasses import FrozenInstanceError
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np
import yaml

from configuration import Configuration, load_config
from scenarios import load_track


class TrackTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.path = self.directory / "track.json"
        self.geometry = {
            "X": [10, 11, 10], "Y": [4, 4, 4],
            "Xl": [10, 11, 12, 13], "Yl": [5, 5, 5, 5],
            "Xr": [10, 11], "Yr": [3, 3],
        }

    def write(self, data):
        self.path.write_text(json.dumps(data), encoding="utf-8")
        return self.path

    def test_geometry_only_preserves_values_order_duplicate_endpoint_and_boundary_counts(self):
        track = load_track(self.write(self.geometry | {"ignored": {"arbitrary": None}}))
        np.testing.assert_array_equal(track.x, [10, 11, 10])
        np.testing.assert_array_equal(track.y, [4, 4, 4])
        self.assertEqual((len(track.x_left), len(track.x_right)), (4, 2))
        self.assertFalse(hasattr(track, "ignored"))
        for optional in ("name", "yaw", "s", "ds", "v_ref"):
            self.assertIsNone(getattr(track, optional))
        with self.assertRaises(ValueError):
            track.x[0] = 99
        with self.assertRaises(FrozenInstanceError):
            track.name = "changed"

    def test_optional_fields_and_explicit_speed_selection(self):
        profiles = {"slow": {"vx": [18, 36, 18]}, "fast": {"vx": [36, 72, 36]}}
        path = self.write(self.geometry | {
            "name": "synthetic", "Yaw": [0, pi, 0], "S": [0, 1, 2], "ds": 1,
            "speed_profiles": profiles,
        })
        track = load_track(path, "fast", speed_unit="km/h")
        np.testing.assert_array_equal(track.v_ref, [10, 20, 10])
        np.testing.assert_array_equal(track.yaw, [0, pi, 0])
        np.testing.assert_array_equal(track.s, [0, 1, 2])
        self.assertEqual(track.ds, 1)
        self.assertEqual(track.name, "synthetic")
        self.assertIsNone(load_track(path).v_ref)
        with self.assertRaisesRegex(ValueError, "units are unspecified"):
            load_track(path, "slow")
        with self.assertRaisesRegex(ValueError, "Unknown speed profile"):
            load_track(path, "missing", speed_unit="m/s")

    def test_ambiguous_yaw_requires_explicit_unit(self):
        path = self.write(self.geometry | {"Yaw": [0, 180, 0]})
        with self.assertRaisesRegex(ValueError, "Yaw units"):
            load_track(path)
        np.testing.assert_array_equal(load_track(path, yaw_unit="deg").yaw, [0, pi, 0])

    def test_invalid_geometry_and_optional_fields(self):
        for changes, message in (
            ({"X": []}, "X must contain at least 2"),
            ({"Y": [0]}, "Y must contain at least 2"),
            ({"X": [[0, 1]]}, "one-dimensional"),
            ({"Y": [4, 4]}, "Y has 2 points"),
            ({"Yl": [0]}, "Yl has 1 points"),
            ({"Xr": [0, "1"]}, "only numbers"),
            ({"Yr": [0, True]}, "only numbers"),
            ({"X": [0, 1, float("nan")]}, "finite"),
            ({"Y": [0, 1, float("inf")]}, "finite"),
            ({"Yaw": [0, 0]}, "Yaw has 2 points"),
            ({"S": [0, 2, 1]}, "nondecreasing"),
            ({"ds": 0}, "positive finite"),
            ({"name": 4}, "name must be a string"),
        ):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, message):
                load_track(self.write(self.geometry | changes))

    def test_missing_required_and_malformed_json(self):
        with self.assertRaisesRegex(ValueError, "Missing required field Xr"):
            load_track(self.write({k: v for k, v in self.geometry.items() if k != "Xr"}))
        self.path.write_text("{!", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Invalid track"):
            load_track(self.path)

    def test_selected_profile_validation(self):
        for values, message in (([10, 20], "expected 3"), ([10, -1, 20], "nonnegative"),
                                ([10, 20, float("inf")], "finite")):
            path = self.write(self.geometry | {"speed_profiles": {"test": {"vx": values}}})
            with self.subTest(values=values), self.assertRaisesRegex(ValueError, message):
                load_track(path, "test", speed_unit="m/s")

    def write_config(self, data):
        path = self.directory / "simulation.yaml"
        path.write_text(yaml.safe_dump(data), encoding="utf-8")
        return path

    def test_scenario_is_optional_and_resolves_relative_path_without_loading_track(self):
        self.assertEqual(load_config(self.write_config({})), Configuration())
        self.assertEqual(load_config(self.write_config({"scenario": None})), Configuration())
        config = load_config(self.write_config({
            "scenario": {"track_file": "assets/center.json", "yaw_unit": "rad"},
            "initial_pose": {"x": 5},
        }))
        self.assertEqual(config.scenario.track_file, self.directory / "assets/center.json")
        self.assertEqual(config.scenario.yaw_unit, "rad")
        self.assertEqual(config.initial_pose.x, 5)
        self.assertIsNone(load_config(self.write_config({"scenario": {"track_file": "missing.json"}})).scenario.yaw_unit)

    def test_scenario_validation(self):
        for scenario, message in (({}, "track_file is required"), ([], "YAML mapping"),
                                  ({"track_file": True}, "path string"),
                                  ({"track_file": "track.json", "yaw_unit": 5}, "yaw_unit"),
                                  ({"track_file": "track.json", "reference_index": 0}, "Unknown field")):
            with self.subTest(scenario=scenario), self.assertRaisesRegex(ValueError, message):
                load_config(self.write_config({"scenario": scenario}))
