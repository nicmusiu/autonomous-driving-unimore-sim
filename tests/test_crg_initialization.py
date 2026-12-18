"""No ASAM installation, customer assets or FMU required."""

from contextlib import chdir
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
import yaml

from configuration import PlanarPose
from models import load_model
from simulator.crg import Initializer, Road
from simulator.vehicle_run import run_vehicle


class CRGInitializationTests(TestCase):
    def setUp(self):
        self.base = Path(self.enterContext(TemporaryDirectory()))
        self.model = self.base / "model.yaml"
        example = (
            Path(__file__).resolve().parents[1] / "config/models/a2rl/model.yaml"
        )
        self.data = yaml.safe_load(example.read_text())
        self.road = self.base / "road.crg"
        self.road.touch()
        self.data["crg_calibration"] = {
            "parameters": {
                k: "port." + k
                for k in (
                    "s",
                    "w",
                    "yaw",
                    "height",
                    "pitch",
                    "roll",
                    "velocity",
                    "gear",
                )
            },
            "fmu_road": str(self.road),
            "mass": 1000,
            "com_x": -1,
            "front_hub": [0, 0.8, 0.27],
            "rear_hub": [-2, 0.7, 0.25],
            "front_contact_offset": 0,
            "rear_contact_offset": 0,
        }
        self.data["crg"] = {"road_file": "road.crg", "library": "grid.so"}
        self.data["external_resources"] = {"tire_directory": "tires"}
        model = self.load()
        self.calibration = model.crg_calibration
        self.config = model.crg
        self.resources = model.external_resources
        self.resources.tire_directory.mkdir()
        for wheel in ("FL", "FR", "RL", "RR"):
            (self.resources.tire_directory / (wheel + ".tir")).write_text(
                "UNLOADED_RADIUS = 0.31\nVERTICAL_STIFFNESS = 245250\n"
            )

    def load(self):
        self.model.write_text(yaml.safe_dump(self.data))
        return load_model(self.model)

    def test_explicit_mode_and_paths(self):
        self.assertEqual(self.config.library, self.base / "grid.so")
        self.assertEqual(self.config.road_file, self.road)
        del self.data["crg"]["library"]
        with self.assertRaisesRegex(ValueError, "library"):
            self.load()
        del self.data["crg"]
        self.assertIsNone(self.load().crg)

    def test_simulator_checks_pose_and_tires_before_opening_road(self):
        def start(pose=None):
            run_vehicle(Mock(), self.base / "data.csv", model_file=self.model, initial_pose=pose,
                        duration=.01, fmu_step=.001, controller_period=.01)

        with patch("simulator.crg.Road") as road:
            with self.assertRaisesRegex(ValueError, "requires initial_pose"):
                start()
            del self.data["external_resources"]
            self.load()
            with self.assertRaisesRegex(ValueError, "external_resources.tire_directory"):
                start(PlanarPose())
            road.assert_not_called()

    def test_external_working_directory_is_scoped_to_the_fmu_run(self):
        runtime = self.base / "runtime"
        runtime.mkdir()
        self.data["external_resources"]["working_directory"] = "runtime"
        self.data["crg_calibration"]["fmu_road"] = "../road.crg"
        self.data["fmu_path"] = "vehicle.fmu"
        self.load()

        def fail(archive, **kwargs):
            self.assertEqual(archive, self.base / "vehicle.fmu")
            self.assertEqual(Path.cwd(), runtime)
            raise RuntimeError("test startup failure")

        with (chdir(self.base), patch("simulator.crg.Road") as road,
              patch("simulator.crg.calculate", return_value={}),
              patch("simulator.vehicle_run.FMUWrapper", side_effect=fail)):
            with self.assertRaisesRegex(RuntimeError, "test startup failure"):
                run_vehicle(Mock(), "data.csv", model_file=self.model, initial_pose=PlanarPose(),
                            duration=.01, fmu_step=.001, controller_period=.01)
            road.return_value.close.assert_called_once()
            self.assertEqual(Path.cwd(), self.base)

    def test_self_contained_profile_needs_only_three_controls(self):
        profile = Path(__file__).resolve().parents[1] / "config/models/educational/model.yaml"
        data = yaml.safe_load(profile.read_text())
        data.pop("visualization")
        self.model.write_text(yaml.safe_dump(data))
        fmu = Mock()
        fmu.has_input.return_value = False
        with (patch("simulator.crg.Initializer") as initializer,
              patch("simulator.vehicle_run.FMUWrapper", return_value=fmu),
              patch("simulator.vehicle_run.SimulationEngine") as engine,
              patch("simulator.vehicle_run.print_timing")):
            run_vehicle(Mock(), self.base / "data.csv", model_file=self.model,
                        duration=.01, fmu_step=.001, controller_period=.01)
            initializer.assert_not_called()
            self.assertIsNone(engine.call_args.kwargs["step_inputs"])
            inputs = fmu.configure_inputs.call_args.args[0]
            self.assertEqual({spec.name for spec in inputs}, {"steering", "throttle", "brake"})

    def test_bad_mapping_and_wrong_road(self):
        self.data["crg_calibration"]["parameters"]["s"] = "port.w"
        self.model.write_text(yaml.safe_dump(self.data))
        with self.assertRaisesRegex(ValueError, "distinct FMU names"):
            load_model(self.model)
        self.data["crg_calibration"]["parameters"]["s"] = "port.s"
        self.data["crg"]["road_file"] = "other.crg"
        (self.base / "other.crg").touch()
        with self.assertRaisesRegex(ValueError, "differs"):
            Initializer(self.load().crg, self.calibration, self.resources)
        with self.assertRaisesRegex(ValueError, "crg_calibration"):
            Initializer(self.config, None, self.resources)

    def test_static_fit_and_mapping_on_rotated_plane(self):
        road = Mock()
        road.frame.return_value = (
            11.0,
            -2.0,
            30.0,
            np.pi / 2,
            0.0,
            0.0,
            np.array([0.0, 0.0, 1.0]),
        )
        road.at.return_value = np.tile([0.0, 0.0, 30.0], (4, 1))
        with patch("simulator.crg.Road", return_value=road) as factory:
            with Initializer(self.config, self.calibration, self.resources) as fit:
                pose = PlanarPose(50, 90, np.pi / 2)
                params = fit(pose)
                np.testing.assert_allclose(
                    road.at.call_args.args[0],
                    [[49.2, 90], [50.8, 90], [49.3, 88], [50.7, 88]],
                )
                self.assertEqual(params, fit(pose))
                self.assertEqual(
                    set(params),
                    {"port." + k for k in ("s", "w", "yaw", "height", "pitch", "roll")},
                )
                self.assertEqual((params["port.s"], params["port.w"]), (11, -2))
                # Each tire carries 2452.5 N and compresses by 10 mm.
                for k, v in {
                    "height": 0.03,
                    "pitch": 0.01,
                    "roll": 0,
                    "yaw": 0,
                }.items():
                    self.assertAlmostEqual(params["port." + k], v)
                road.at.return_value[0, 2] += 0.1
                with self.assertRaisesRegex(ValueError, "all four tires"):
                    fit(pose)
                road.at.side_effect = ValueError("outside surface")
                with self.assertRaisesRegex(ValueError, "outside"):
                    fit(pose)
            factory.assert_called_once()
            road.close.assert_called_once()

    def test_native_domain_checks_and_release(self):
        lib = Mock()

        def open_road(path, metadata):
            metadata[:6] = [0, 100, -5, 5, 0.1, 0.1]
            return 1

        lib.road_open.side_effect = open_road

        def project(cp, n, p):
            p[:, 2:] = [40, 6, 2, 0]

        lib.project.side_effect = project
        with patch("simulator.crg.ct.CDLL", return_value=lib):
            with (
                self.assertRaisesRegex(ValueError, "outside"),
                Initializer(self.config, self.calibration, self.resources) as fit,
            ):
                fit(PlanarPose())
            lib.crgMemRelease.assert_called_once()
            lib.road_open.return_value = -1
            lib.road_open.side_effect = None
            with self.assertRaisesRegex(ValueError, "Cannot load"):
                Road(self.road, self.config.library)
            self.assertEqual(lib.crgMemRelease.call_count, 2)
