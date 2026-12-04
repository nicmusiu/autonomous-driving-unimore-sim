from math import tau
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

import yaml

from configuration import GearControllerConfig, ProportionalSpeedConfig, load_config
from controllers import VehicleCommand
from controllers.factory import CombinedController
from controllers.longitudinal import AutomaticGearController, ProportionalSpeedController


class LongitudinalControlTests(TestCase):
    def test_automatic_gears_shift_one_at_a_time_with_simulation_time_cooldown(self):
        controller = AutomaticGearController(GearControllerConfig(n_gears=3))
        for time, rpm, engaged, selected in (
            (0.0, 5500, 1, 1),
            (0.125, 5000, 1, 1),
            (0.25, 5500, 1, 2),
            (0.5, 5500, 2, 2),
            (0.75, 5500, 2, 3),
            (1.25, 5500, 3, 3),
            (1.5, 2000, 3, 3),
            (1.75, 1500, 3, 2),
            (2.0, 1500, 2, 2),
            (2.25, 1500, 2, 1),
            (2.75, 1500, 1, 1),
        ):
            with self.subTest(time=time):
                self.assertEqual(controller.compute(time, rpm / (60 / tau), engaged), selected)

    def test_combined_reset_restores_first_gear_and_clears_shift_time(self):
        controller = CombinedController(
            Mock(compute=Mock(return_value=0.1)),
            ProportionalSpeedController(5, 0.2, 0.1),
            AutomaticGearController(GearControllerConfig()),
        )
        state = SimpleNamespace(vx=3, engine_speed=5500 / (60 / tau), current_gear=1)
        self.assertEqual(controller.compute(0, state), VehicleCommand(0.4, 0, 0.1, 1))
        self.assertEqual(controller.compute(5, state).gear, 2)
        controller.reset()
        self.assertEqual(controller.compute(0, state).gear, 1)
        self.assertEqual(controller.compute(0.25, state).gear, 2)

    def test_gear_settings_load_and_validate_thresholds(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "test.yaml"
            self.assertFalse(load_config().controller.gear_controller.enabled)
            path.write_text("controller:\n  gear_controller: {enabled: true, n_gears: 4}\n", encoding="utf-8")
            self.assertEqual(load_config(path).controller.gear_controller, GearControllerConfig(True, 4))
            path.write_text("controller:\n  gear_controller: {rpm_down: 5000}\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "rpm_down must be below rpm_up"):
                load_config(path)

    def test_acceleration_braking_and_zero_error(self):
        controller = ProportionalSpeedController(5.0, 0.2, 0.1)
        for speed, expected in ((3.0, (0.4, 0.0)), (7.0, (0.0, 0.2)), (5.0, (0.0, 0.0))):
            with self.subTest(speed=speed):
                self.assertEqual(controller.compute(speed), expected)

    def test_pedals_saturate_and_are_mutually_exclusive(self):
        controller = ProportionalSpeedController(5.0, 0.2, 0.1)
        self.assertEqual(controller.compute(-1.0), (1.0, 0.0))
        self.assertEqual(controller.compute(20.0), (0.0, 1.0))
        for speed in range(-5, 25):
            throttle, brake = controller.compute(speed)
            self.assertEqual(throttle * brake, 0)
            self.assertLessEqual(max(throttle, brake), 1)

    def test_gains_can_be_disabled_independently(self):
        self.assertEqual(ProportionalSpeedController(5, 0, 0.1).compute(3), (0, 0))
        self.assertEqual(ProportionalSpeedController(5, 0.2, 0).compute(7), (0, 0))

    def test_configuration_defaults_and_rejects_negative_gains(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "test.yaml"

            def parse(settings):
                path.write_text(yaml.safe_dump({"controller": {"longitudinal": settings}}), encoding="utf-8")
                return load_config(path).controller.longitudinal

            self.assertEqual(parse({}), ProportionalSpeedConfig(5, 0.2, 0.1))
            self.assertEqual(parse({"type": "proportional", "target_speed": 7}),
                             ProportionalSpeedConfig(7, 0.2, 0.1))
            with self.assertRaisesRegex(ValueError, "longitudinal.kp_brake"):
                parse({"kp_brake": -1})
