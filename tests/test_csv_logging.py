import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

import yaml

from communication.messages import FRONT_WHEEL_STEERING, decode_state, decode_telemetry, encode_state
from controllers import VehicleCommand
from simulator.csv_logging import load_logging_config
from simulator.vehicle_run import run_vehicle, state_variables


class CSVLoggingTests(TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.settings = self.directory / "logging.yaml"

    def test_invalid_settings(self):
        for raw, message in (
            ('{"signals":{"no_such_signal":"Value"}}', "Unknown CSV signal"),
            ('{"signals":{"yaw":"Same","yaw_rate":"Same"}}', "Duplicate CSV alias"),
            ('{"signals":{"yaw":"t [s]"}}', "Duplicate CSV alias"),
            ('{"additional_signals":{"fmu.signal":"t [s]"}}', "Duplicate CSV alias"),
            ('{"additional_signals":[]}', "exact FMU variable names"),
            ("signals:\n  yaw: A\n  yaw: B\n", "Duplicate field"),
            ('{"sample_period":0.0015}', "integer multiple"),
            ('{"sample_period":0}', "positive finite"),
            ('{"sample_period":true}', "positive finite"),
            ('sample_period: .inf', "positive finite"),
            ('{"signals":[]}', "map internal names"),
            ('{"signals":{"yaw":""}}', "nonempty"),
        ):
            with self.subTest(raw=raw):
                self.settings.write_text(raw, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, message):
                    load_logging_config(self.settings, 0.001)

    def test_csv_mask_reorders_renames_and_leaves_telemetry_intact(self):
        self.settings.write_text(yaml.safe_dump({
            "sample_period": 0.003,
            "signals": {
                "wheel_angular_velocities.4": "Rear right, speed [rad/s]",
                "sim_time": "Time [s]",
                "lateral_error": "Error [m]",
            },
        }, sort_keys=False) + "  # yaw_rate: Yaw rate [rad/s]\n", encoding="utf-8")
        logging = load_logging_config(self.settings, 0.001)
        fmu = Mock()
        fmu.step.return_value = 0.1
        wheel = state_variables["wheel_angular_velocities"][3]
        fmu.get_outputs.side_effect = lambda names: {name: 42 if name == wheel else 0 for name in names}
        controller = Mock()
        controller.compute.return_value = VehicleCommand(0.7, 0, 0.2)
        out = self.directory / "data.csv"
        samples = []
        with patch("simulator.vehicle_run.FMUWrapper", return_value=fmu):
            run_vehicle(controller, out, archive="unused.fmu", duration=0.005, fmu_step=0.001,
                        controller_period=0.002, logging=logging, telemetry_callback=samples.append)
        with out.open(newline="", encoding="utf-8") as stream:
            self.assertEqual(list(csv.reader(stream)), [
                ["Rear right, speed [rad/s]", "Time [s]", "Error [m]"],
                ["42", "0.0", ""], ["42", "0.003", ""],
            ])
        self.assertEqual([sample.sim_time for sample in samples], [0.0, 0.003])
        self.assertEqual(samples[-1].applied_command, VehicleCommand(0.7, 0, 0.2))
        self.assertEqual(samples[-1].wheel_angular_velocities, (0, 0, 0, 42))
        self.assertEqual([call.args[0] for call in controller.compute.call_args_list], [0, 0.002, 0.004])
        self.assertEqual(fmu.step.call_count, 5)
        self.assertEqual(fmu.get_outputs.call_count, 4)

    def test_time_is_added_for_empty_signal_mask(self):
        self.settings.write_text('signals:\n  # longitudinal_velocity: "Speed [m/s]"\n', encoding="utf-8")
        logging = load_logging_config(self.settings, 0.001)
        self.assertEqual(logging.sample_period, 0.02)
        self.assertEqual(logging.columns, (("sim_time", "t [s]"),))
        self.assertEqual(logging.additional_signals, ())

    def test_additional_signals_are_sampled_for_csv_and_telemetry(self):
        self.settings.write_text(
            'sample_period: 0.003\nsignals: {}\nadditional_signals:\n'
            '  Example.real: "extra [m]"\n  Example.flag: "flag [1]"\n  # Example.disabled: disabled\n',
            encoding="utf-8",
        )
        logging = load_logging_config(self.settings, 0.001)
        fmu = Mock()
        fmu.step.return_value = 0.1

        def get_outputs(names):
            extra = {"Example.real": fmu.step.call_count, "Example.flag": True}
            return {name: extra.get(name, 0) for name in names}

        fmu.get_outputs.side_effect = get_outputs
        controller = Mock()
        controller.compute.return_value = VehicleCommand(0.7, 0, 0.2)
        out = self.directory / "data.csv"
        publish = Mock()
        with patch("simulator.vehicle_run.FMUWrapper", return_value=fmu):
            run_vehicle(controller, out, archive="unused.fmu", duration=0.006, fmu_step=0.001,
                        controller_period=0.002, logging=logging, telemetry_callback=publish)
        fmu.prepare_outputs.assert_called_once()
        self.assertEqual(tuple(fmu.prepare_outputs.call_args.args[0]), ("Example.real", "Example.flag"))
        calls = [item[0] for item in fmu.mock_calls]
        self.assertLess(calls.index("prepare_outputs"), calls.index("initialize"))
        reads = [item.args[0] for item in fmu.get_outputs.call_args_list]
        self.assertEqual(sum("Example.real" in names and "Example.flag" in names for names in reads), 3)
        self.assertFalse(any("Example.disabled" in names for names in reads))
        state = publish.call_args.args[0]
        packet = encode_state(state, **publish.call_args.kwargs)
        self.assertEqual(decode_telemetry(packet).additional_signals, {"Example.real": 6, "Example.flag": True})
        self.assertEqual(decode_state(packet), state)
        with out.open(newline="", encoding="utf-8") as stream:
            self.assertEqual(list(csv.reader(stream)), [
                ["t [s]", "extra [m]", "flag [1]"], ["0.0", "0", "True"],
                ["0.003", "3", "True"], ["0.006", "6", "True"],
            ])

    def test_optional_wheel_telemetry_with_missing_fmu_variables(self):
        left, right = FRONT_WHEEL_STEERING
        self.settings.write_text(yaml.safe_dump({
            "sample_period": 0.003,
            "signals": {},
            "optional_telemetry_signals": [left, right],
        }))
        logging = load_logging_config(self.settings, 0.001)
        missing_wheel, available_wheel, *_ = state_variables["wheel_angular_velocities"]
        absent = {right, missing_wheel, f"vehicle.{missing_wheel}"}
        fmu = Mock()
        fmu.has_variable.side_effect = lambda name: name not in absent
        fmu.step.return_value = 0.1

        def read_outputs(names):
            self.assertTrue(absent.isdisjoint(names))
            self.assertNotIn(None, names)
            values = {left: 0.2, available_wheel: -5}
            return {name: values.get(name, 0) for name in names}

        fmu.get_outputs.side_effect = read_outputs
        controller = Mock()
        controller.compute.return_value = VehicleCommand(0, 0, 0)
        publish = Mock()
        out = self.directory / "data.csv"
        with patch("simulator.vehicle_run.FMUWrapper", return_value=fmu):
            run_vehicle(controller, out, archive="unused.fmu", duration=0.003, fmu_step=0.001,
                        controller_period=0.002, logging=logging, telemetry_callback=publish)
        for args, kwargs in publish.call_args_list:
            sample = decode_telemetry(encode_state(*args, **kwargs))
            self.assertEqual(sample.additional_signals, {left: 0.2})
            self.assertEqual(sample.wheel_angular_velocities, (0, -5, 0, 0))
        with out.open(newline="") as stream:
            self.assertEqual(list(csv.reader(stream)), [["t [s]"], ["0.0"], ["0.003"]])

    def test_invalid_fmu_name_fails_before_initializing(self):
        self.settings.write_text("additional_signals: {not.available: bad}\n", encoding="utf-8")
        logging = load_logging_config(self.settings, 0.001)
        out = self.directory / "data.csv"
        with patch("simulator.vehicle_run.FMUWrapper") as factory:
            factory.return_value.prepare_outputs.side_effect = ValueError("FMU variable not found: not.available")
            with self.assertRaisesRegex(ValueError, "additional_signals.*not.available"):
                run_vehicle(Mock(), out, archive="unused.fmu", duration=0.006, fmu_step=0.001,
                            controller_period=0.002, logging=logging)
            factory.return_value.initialize.assert_not_called()
        self.assertFalse(out.exists())
