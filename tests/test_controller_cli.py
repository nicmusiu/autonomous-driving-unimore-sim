from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from math import pi, sin
from unittest import TestCase
from unittest.mock import patch

from controllers import ConstantCommandGenerator, SineCommandGenerator, VehicleCommand
from run_controller import main


class ControllerCLITests(TestCase):
    def run_cli(self, *args):
        with (
            patch("sys.argv", ["run_controller.py", *args]),
            patch("run_controller.ControllerServer") as server,
            redirect_stdout(StringIO()),
        ):
            server.return_value.serve_forever.side_effect = KeyboardInterrupt
            main()
        server.assert_called_once()
        server.return_value.serve_forever.assert_called_once_with()
        server.return_value.close.assert_called_once_with()
        return server.call_args.args

    def test_constant_controller_is_default_and_can_be_selected(self):
        for args in ((), ("--controller", "constant")):
            with self.subTest(args=args):
                controller, endpoint = self.run_cli(*args)
                self.assertIsInstance(controller, ConstantCommandGenerator)
                self.assertEqual(controller.compute(0.5), VehicleCommand(1.0, 0.0, 0.0))
                self.assertEqual(endpoint, "tcp://127.0.0.1:5555")

    def test_sine_controller_uses_custom_endpoint(self):
        endpoint = "tcp://127.0.0.1:5560"
        controller, actual_endpoint = self.run_cli("--controller", "sine", "--endpoint", endpoint)
        self.assertIsInstance(controller, SineCommandGenerator)
        self.assertEqual(actual_endpoint, endpoint)
        self.assertEqual(controller.compute(0.0), VehicleCommand(0.4, 0.0, 0.0))
        self.assertAlmostEqual(controller.compute(0.5).steering, 2.0 * sin(pi / 10))

    def test_invalid_controller_exits_before_starting_server(self):
        with (
            patch("sys.argv", ["run_controller.py", "--controller", "unknown"]),
            patch("run_controller.ControllerServer") as server,
            redirect_stderr(StringIO()),
            self.assertRaises(SystemExit) as error,
        ):
            main()
        self.assertEqual(error.exception.code, 2)
        server.assert_not_called()
