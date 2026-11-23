from math import inf, nan, pi
from unittest import TestCase

from controllers import BaseController, ConstantCommandGenerator, SineCommandGenerator, VehicleCommand


class ControllerTests(TestCase):
    def test_constant_command_is_independent_of_time_and_vehicle_state(self):
        controller = ConstantCommandGenerator(throttle=1.0, brake=0.0, steering=-0.2)
        self.assertIsInstance(controller, BaseController)
        expected = VehicleCommand(throttle=1.0, brake=0.0, steering=-0.2)
        self.assertEqual(controller.compute(0.0), expected)
        self.assertEqual(controller.compute(10.0, vehicle_state={"speed": 30.0}), expected)

    def test_sine_steering_uses_frequency_in_hz_and_keeps_pedals_constant(self):
        controller = SineCommandGenerator(
            amplitude=0.4, frequency=2.0, offset=0.1, throttle=0.6, brake=0.2
        )
        for sim_time, expected in [(0.0, 0.1), (0.125, 0.5), (0.375, -0.3), (0.5, 0.1)]:
            with self.subTest(sim_time=sim_time):
                command = controller.compute(sim_time)
                self.assertAlmostEqual(command.steering, expected)
                self.assertEqual((command.throttle, command.brake), (0.6, 0.2))

    def test_sine_phase_is_in_radians(self):
        controller = SineCommandGenerator(amplitude=0.5, frequency=1.0, phase=pi / 2)
        self.assertAlmostEqual(controller.compute(0.0).steering, 0.5)
        self.assertAlmostEqual(controller.compute(0.25).steering, 0.0)
        self.assertAlmostEqual(controller.compute(0.5).steering, -0.5)

    def test_invalid_pedal_values_are_rejected(self):
        for pedal in ("throttle", "brake"):
            for invalid in (-0.01, 1.01, inf, nan):
                with self.subTest(pedal=pedal, value=invalid):
                    with self.assertRaisesRegex(ValueError, pedal):
                        ConstantCommandGenerator(**{pedal: invalid})
                    with self.assertRaisesRegex(ValueError, pedal):
                        SineCommandGenerator(amplitude=0.5, frequency=1.0, **{pedal: invalid})

    def test_invalid_steering_configuration_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "steering"):
            ConstantCommandGenerator(steering=inf)
        for name, invalid in [
            ("amplitude", -0.1),
            ("amplitude", nan),
            ("frequency", -1.0),
            ("frequency", inf),
            ("phase", nan),
            ("offset", inf),
        ]:
            with self.subTest(parameter=name, value=invalid):
                parameters = {"amplitude": 0.5, "frequency": 1.0}
                parameters[name] = invalid
                with self.assertRaisesRegex(ValueError, "steering" if name == "offset" else name):
                    SineCommandGenerator(**parameters)
