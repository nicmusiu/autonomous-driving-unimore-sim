from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import yaml

from configuration import ProportionalSpeedConfig, load_config
from controllers.longitudinal import ProportionalSpeedController


class LongitudinalControlTests(TestCase):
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
                path.write_text(yaml.safe_dump({"controller": {"pure_pursuit": settings}}), encoding="utf-8")
                return load_config(path).controller.pure_pursuit

            self.assertEqual(parse({}).speed_control, ProportionalSpeedConfig(5, 0.2, 0.1))
            with self.assertRaisesRegex(ValueError, "speed_control"):
                parse({"speed_control": None})
            self.assertEqual(parse({"speed_control": {}}).speed_control, ProportionalSpeedConfig(5, 0.2, 0.1))
            with self.assertRaisesRegex(ValueError, "speed_control.kp_brake"):
                parse({"speed_control": {"kp_brake": -1}})
