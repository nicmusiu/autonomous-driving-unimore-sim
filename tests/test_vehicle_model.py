from dataclasses import FrozenInstanceError
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import yaml

from configuration import Configuration, ReferencePose, load_config
from models import ModelData, load_model


class VehicleModelTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.path = self.directory / "model.yaml"
        self.model = {
            "name": "Synthetic test vehicle",
            "geometry": {"wheelbase": 3, "lf": 1, "lr": 2, "front_track": 1.6, "rear_track": 1.7},
            "mass_properties": {"mass": 1800, "chassis_mass": 1400, "Izz": 2100},
            "reference_points": {
                "chassis_origin": [0, 0, 0], "center_of_mass": [-1, 0.2, 0.4],
                "front_axle": [0, 0, 0], "rear_axle": [-3, 0, 0],
            },
            "steering": {"ratio": 18, "command_min": -0.8, "command_max": 0.9},
            "tires": {"unloaded_radius": 0.35},
        }

    def write(self, values, path=None):
        path = self.path if path is None else path
        path.write_text(yaml.safe_dump(values), encoding="utf-8")
        return path

    def test_model_parameters_are_typed_and_immutable(self):
        model = load_model(self.write(self.model))
        self.assertIsInstance(model, ModelData)
        self.assertEqual(model.name, "Synthetic test vehicle")
        self.assertIs(type(model.geometry.wheelbase), float)
        self.assertEqual(model.mass_properties.Izz, 2100.0)
        self.assertEqual(model.reference_points.rear_axle, (-3.0, 0.0, 0.0))
        self.assertEqual(model.steering.ratio, 18.0)
        self.assertEqual(model.tires.unloaded_radius, 0.35)
        with self.assertRaises(FrozenInstanceError):
            model.geometry.wheelbase = 4
        with self.assertRaises(TypeError):
            model.reference_points.rear_axle[0] = -4

    def test_model_paths_are_relative_to_the_selected_profile(self):
        folder = self.directory / "vehicle"
        folder.mkdir()
        self.write(self.model | {
            "fmu_path": "car.fmu",
            "crg": {"road_file": "../road.crg", "library": "lib/grid.so"},
            "external_resources": {"working_directory": "runtime", "tire_directory": "tires"},
            "visualization": {"vehicle_height": 1.3, "mesh_path": "cad/body.obj", "mesh_com_z": -.1,
                              "sprite_path": "assets/vehicle_top.png"},
        }, folder / "model.yaml")
        config = load_config(self.write({"model": {"model_file": "vehicle/model.yaml"}}))
        model = load_model(config.model.model_file)
        self.assertEqual(model.fmu_path, folder / "car.fmu")
        self.assertEqual(model.crg.road_file, self.directory / "road.crg")
        self.assertEqual(model.crg.library, folder / "lib/grid.so")
        self.assertEqual(model.external_resources.working_directory, folder / "runtime")
        self.assertEqual(model.external_resources.tire_directory, folder / "tires")
        self.assertEqual(model.visualization.mesh_path, folder / "cad/body.obj")
        self.assertEqual(model.visualization.sprite_path, folder / "assets/vehicle_top.png")
        self.assertEqual(model.visualization.mesh_com_z, -.1)
        self.assertEqual(model.visualization.vehicle_height, 1.3)

    def test_optional_engine_recording(self):
        self.assertIsNone(load_model(self.write(self.model)).audio)
        settings = {"engine_path": "assets/idle.wav"}
        audio = load_model(self.write(self.model | {"audio": settings})).audio
        self.assertEqual(audio.engine_path, self.directory / "assets/idle.wav")
        self.assertEqual((audio.reference_rpm, audio.volume), (1000, .3))
        for key, invalid in (("engine_path", ""), ("reference_rpm", 0), ("volume", 1.1),
                             ("volume", -1), ("volume", True)):
            with self.subTest(key=key, invalid=invalid), self.assertRaisesRegex(ValueError, "audio"):
                load_model(self.write(self.model | {"audio": settings | {key: invalid}}))

    def test_optional_sections_and_invalid_profile_fields(self):
        model = load_model(self.write(self.model | {"fmu_path": "single.fmu"}))
        self.assertIsNone(model.crg)
        self.assertIsNone(model.external_resources.tire_directory)
        self.assertIsNone(model.external_resources.working_directory)
        self.assertIsNone(model.visualization.mesh_path)
        self.assertIsNone(model.visualization.sprite_path)
        for changes, message in (
            ({"fmu_path": ""}, "fmu_path"),
            ({"crg": {"road_file": "road.crg", "library": "grid.so", "tire_directory": "t"}}, "crg.tire_directory"),
            ({"external_resources": {"tire_directory": 2}}, "external_resources.tire_directory"),
            ({"visualization": {"mesh_wheelbase": 0}}, "positive"),
            ({"visualization": {"mesh_com_z": float("inf")}}, "finite"),
        ):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, message):
                load_model(self.write(self.model | changes))

    def test_missing_and_unknown_fields(self):
        for section in self.model:
            with self.subTest(section=section), self.assertRaisesRegex(ValueError, f"Missing.*model.{section}"):
                load_model(self.write({key: value for key, value in self.model.items() if key != section}))
        with self.assertRaisesRegex(ValueError, "Missing.*steering.command_max"):
            load_model(self.write(self.model | {"steering": {"ratio": 18, "command_min": -1}}))
        with self.assertRaisesRegex(ValueError, "Unknown field geometry.typo"):
            load_model(self.write(self.model | {"geometry": self.model["geometry"] | {"typo": 1}}))

    def test_invalid_types_and_ranges(self):
        for section, field, value, message in (
            ("geometry", "wheelbase", 0, "positive"),
            ("geometry", "lf", -1, "positive"),
            ("geometry", "rear_track", True, "finite number"),
            ("tires", "unloaded_radius", "0.35", "finite number"),
            ("mass_properties", "mass", float("nan"), "finite number"),
            ("mass_properties", "Izz", float("inf"), "finite number"),
            ("mass_properties", "chassis_mass", 1900, "exceed total mass"),
            ("steering", "ratio", -1, "positive"),
            ("steering", "command_min", 0.9, "smaller than command_max"),
            ("steering", "command_min", 0.5, "include zero"),
            ("reference_points", "rear_axle", [0, 0], "exactly three coordinates"),
            ("reference_points", "center_of_mass", [0, False, 0], "finite number"),
        ):
            with self.subTest(section=section, field=field), self.assertRaisesRegex(ValueError, message):
                load_model(self.write(self.model | {section: self.model[section] | {field: value}}))
        with self.assertRaisesRegex(ValueError, "model.name must be a nonempty string"):
            load_model(self.write(self.model | {"name": " "}))

    def test_geometry_consistency_tolerates_rounding_without_adjusting_values(self):
        model = load_model(self.write(self.model | {
            "geometry": self.model["geometry"] | {"lf": 1.0002, "lr": 1.9999},
        }))
        self.assertEqual(model.geometry.lf, 1.0002)
        self.assertEqual(model.geometry.lr, 1.9999)
        for changes, message in (
            ({"geometry": self.model["geometry"] | {"lf": 1.01}}, r"lf \+ lr"),
            ({"reference_points": self.model["reference_points"] | {"rear_axle": [-3.01, 0, 0]}}, "axle X separation"),
            ({"reference_points": self.model["reference_points"] | {"center_of_mass": [-1.01, 0, 0]}}, "front-axle-to-CoM"),
        ):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, message):
                load_model(self.write(self.model | changes))

    def test_invalid_yaml_and_missing_model_file(self):
        with self.assertRaisesRegex(ValueError, "Invalid vehicle model.*model.yaml"):
            load_model(self.path)
        self.path.write_text("{invalid", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Invalid vehicle model"):
            load_model(self.path)

    def test_shared_config_resolves_path_without_opening_model(self):
        path = self.directory / "run.yaml"
        cfg = load_config(self.write({
            "scenario": {"track_file": "center.json"}, "initial_pose": {"reference_index": 2},
            "model": {"model_file": "models/not-present.yaml"},
        }, path))
        self.assertEqual(cfg.model.model_file, self.directory / "models/not-present.yaml")
        self.assertEqual(cfg.scenario.track_file, self.directory / "center.json")
        self.assertEqual(cfg.initial_pose, ReferencePose(2))

    def test_model_section_is_optional_and_strict(self):
        for values in ({}, {"model": None}):
            with self.subTest(values=values):
                self.assertEqual(load_config(self.write(values)), Configuration())
        for section, message in (
            ({}, "model.model_file is required"),
            ({"model_file": ""}, "nonempty path string"),
            ({"model_file": "test.yaml", "mass": 1}, "Unknown field model.mass"),
        ):
            with self.subTest(section=section), self.assertRaisesRegex(ValueError, message):
                load_config(self.write({"model": section}))
