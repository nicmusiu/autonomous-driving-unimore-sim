from dataclasses import replace
from importlib.util import find_spec
from math import pi, tau
import os
from pathlib import Path
from unittest import TestCase, skipUnless
from unittest.mock import Mock
from xml.etree import ElementTree
from zipfile import ZipFile

from communication.messages import CommandSample, decode_state, decode_telemetry, encode_state
from models import load_model
from controllers import BaseController, VehicleCommand
from simulator.simulation_engine import SimulationEngine, VehicleState
from simulator.vehicle_run import state_variables
from visualization.dynamics import acceleration_g, engine_rpm, pedal_percent, speed_kmh, steering_rotation
from visualization.telemetry_buffer import TelemetryBuffer, TelemetryStatus


fmu_file = load_model(Path(__file__).resolve().parents[1] / "config/models/educational/model.yaml").fmu_path

SIGNALS = {
    "position_x": ("totalMass.r_cm_0[1]", "m"),
    "position_y": ("totalMass.r_cm_0[2]", "m"),
    "chassis_x": ("vehicle.motion.chassisFrame.r_0[1]", "m"),
    "chassis_y": ("vehicle.motion.chassisFrame.r_0[2]", "m"),
    "longitudinal_velocity": ("vehicle.body.sensors.velocitySensor.v[1]", "m/s"),
    "lateral_velocity": ("vehicle.body.sensors.velocitySensor.v[2]", "m/s"),
    "yaw_rate": ("vehicle.motion.chassisFrame.R.w[3]", "rad/s"),
    "longitudinal_acceleration": ("vehicle.body.sensors.accelerationSensor.a[1]", "m/s2"),
    "lateral_acceleration": ("vehicle.body.sensors.accelerationSensor.a[2]", "m/s2"),
    "current_gear": ("controlBus.transmissionControlBus.currentGear", None),
}
MATRIX = ("vehicle.motion.chassisFrame.R.T[1,1]", "vehicle.motion.chassisFrame.R.T[1,2]")
REAR_WHEELS = (
    ("vehicle.wheel_3.wheelBus.hubData.hubFrame.r_0[1]", "vehicle.wheel_3.wheelBus.hubData.hubFrame.r_0[2]"),
    ("vehicle.wheel_4.wheelBus.hubData.hubFrame.r_0[1]", "vehicle.wheel_4.wheelBus.hubData.hubFrame.r_0[2]"),
)


class DynamicsTests(TestCase):
    def test_exact_fmu_signal_names(self):
        self.assertEqual({field: state_variables[field] for field in SIGNALS},
                         {field: name for field, (name, _) in SIGNALS.items()})
        self.assertEqual(state_variables["yaw_matrix"], MATRIX)
        self.assertEqual(state_variables["rear_wheel_centers"], REAR_WHEELS)

    @skipUnless(fmu_file.is_file(), "Local vehicle FMU is unavailable")
    def test_local_fmu_metadata(self):
        with ZipFile(fmu_file) as archive:
            description = ElementTree.fromstring(archive.read("modelDescription.xml"))
        variables = {node.get("name"): node[0] for node in description.findall("ModelVariables/ScalarVariable")}
        types = {node.get("name"): node[0] for node in description.findall("TypeDefinitions/SimpleType")}
        for name, unit in [*SIGNALS.values(), *((name, None) for name in MATRIX),
                           *((name, "m") for wheel in REAR_WHEELS for name in wheel)]:
            with self.subTest(name=name):
                variable = variables[name]
                self.assertEqual(variable.tag, "Integer" if name == state_variables["current_gear"] else "Real")
                declared_type = types.get(variable.get("declaredType"), {})
                self.assertEqual(variable.get("unit") or declared_type.get("unit"), unit)

    def make_engine(self, fmu, callback, controller=None):
        if controller is None:
            controller = Mock(spec=BaseController)
            controller.compute.return_value = VehicleCommand(0.6, 0.3, -0.2)
        return SimulationEngine(
            fmu, controller,
            dt_fmu=0.001, dt_controller=0.002, state_variables=state_variables,
            output_names=(state_variables["longitudinal_velocity"],),
            dt_sample=0.001, sample_callback=lambda state, outputs, tat: callback(state),
        )

    def test_yaw_extraction_pose_and_held_commands(self):
        for matrix, expected in [
            ((1, 0), 0.0),
            ((0, 1), pi / 2),
            ((0, -1), -pi / 2),
        ]:
            with self.subTest(yaw=expected):
                fmu = Mock()
                values = {
                    name: index for index, (name, _) in enumerate(SIGNALS.values(), start=10)
                }
                values.update(zip(MATRIX, matrix, strict=True))
                values.update(zip((*REAR_WHEELS[0], *REAR_WHEELS[1]), (7, 12, 8, 10), strict=True))
                values.update(dict.fromkeys([state_variables["engine_speed"], *state_variables["wheel_angular_velocities"]], 1))
                fmu.get_outputs.side_effect = lambda names: {name: values[name] for name in names}
                fmu.step.return_value = 0.2
                telemetry = []
                controller = Mock()
                first, second = VehicleCommand(0.6, 0.3, -0.2), VehicleCommand(0.8, 0, 0.4)
                controller.compute.side_effect = [first, second]
                engine = self.make_engine(
                    fmu, lambda state: telemetry.append((state, fmu.set_inputs.call_count)), controller
                )
                engine.run(0.0, 0.003)
                self.assertEqual([state.sim_time for state, _ in telemetry], [0, .001, .002, .003])
                self.assertEqual([state.applied_command for state, _ in telemetry], [first, first, second, second])
                self.assertEqual([writes for _, writes in telemetry], [1, 2, 3, 3])
                state = telemetry[0][0]
                self.assertEqual((state.rear_axle_x, state.rear_axle_y), (7.5, 11))
                self.assertEqual((state.com_x, state.com_y), (10, 11))
                self.assertEqual((state.vx, state.vy), (state.longitudinal_velocity, state.lateral_velocity))
                for field, (name, _) in SIGNALS.items():
                    self.assertEqual(getattr(state, field), values[name])
                self.assertEqual(state.yaw, expected)
                self.assertEqual(fmu.get_outputs.call_count, 4)
                for query in fmu.get_outputs.call_args_list:
                    self.assertEqual(query.args[0].count(state_variables["longitudinal_velocity"]), 1)

    def test_missing_signal_surfaces_error_and_closes_fmu(self):
        fmu = Mock()
        fmu.get_outputs.side_effect = ValueError(f"Unknown FMU variable: {MATRIX[1]}")
        with self.assertRaisesRegex(ValueError, r"R\.T\[1,2\]"):
            self.make_engine(fmu, Mock()).run(0.0, 0.003)
        fmu.step.assert_not_called()
        fmu.close.assert_called_once()

    def test_extended_wire_round_trip_and_legacy_state(self):
        legacy = VehicleState(0, 10, tau, 2, (1, 2, 3, 4))
        self.assertEqual(decode_state(encode_state(legacy)), legacy)
        self.assertIsNone(decode_telemetry(encode_state(legacy)).applied_command)
        state = replace(legacy, position_x=1, position_y=2, yaw=-1, lateral_velocity=2, yaw_rate=0.3,
                        longitudinal_acceleration=4, lateral_acceleration=-5,
                        applied_command=VehicleCommand(0.75, 0.25, 4))
        wire = encode_state(state)
        self.assertEqual(decode_state(wire), state)
        sample = decode_telemetry(wire)
        self.assertEqual(sample.applied_command, CommandSample(0.75, 0.25, 4))
        self.assertEqual(sample.yaw, -1)
        self.assertIsNone(decode_telemetry(encode_state(replace(state, position_x=float("nan")))).position_x)

    def test_display_conversions_and_bounded_pose_history(self):
        self.assertEqual(speed_kmh(10), 36)
        self.assertAlmostEqual(engine_rpm(10 * tau), 600)
        self.assertEqual(acceleration_g(-9.80665), -1)
        self.assertEqual(pedal_percent(0.25), 25)
        self.assertAlmostEqual(steering_rotation(3 * pi / 2), -270)
        self.assertAlmostEqual(steering_rotation(-3 * pi / 2), 270)
        history = TelemetryBuffer(capacity=2)
        state = VehicleState(0, 0, 0, 1, (0, 0, 0, 0))
        for index in range(3):
            history.append(decode_telemetry(encode_state(replace(state, position_x=index))), index)
        self.assertEqual([sample.position_x for sample in history.samples], [1, 2])
        self.assertEqual(history.status(3), TelemetryStatus.STALE)

    @skipUnless(find_spec("PySide6") and find_spec("pyqtgraph"), "Optional GUI dependencies are unavailable")
    def test_dashboard_offscreen_pose_pedals_and_legacy_samples(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtCore import QPointF
        from pyqtgraph import mkQApp
        from visualization.dashboard import TelemetryDashboard

        app = mkQApp()
        legacy = VehicleState(0, 10, 10 * tau, 2, (1, 2, 3, 4))
        state = replace(
            legacy, sim_time=1, position_x=10, position_y=20, yaw=pi / 2,
            lateral_velocity=2, yaw_rate=-pi / 2, longitudinal_acceleration=9.80665,
            lateral_acceleration=-9.80665, applied_command=VehicleCommand(0.75, 0.25, 3 * pi / 2),
        )
        subscriber = Mock()
        subscriber.receive_sample.side_effect = [
            decode_telemetry(encode_state(sample)) if sample else None
            for sample in (legacy, None, state, None, legacy, None)
        ]
        window = TelemetryDashboard(subscriber, TelemetryBuffer(capacity=2))
        window._timer.stop()
        window.show()
        try:
            app.processEvents()
            window._refresh()
            self.assertFalse(window._scene._marker.isVisible())
            self.assertEqual(window._driver_inputs.angle.text(), "—")
            window._refresh()
            self.assertTrue(window._scene._marker.isVisible())
            nose = window._scene._marker.mapToParent(QPointF(550, 115))
            self.assertAlmostEqual(nose.x(), 10.0)
            self.assertGreater(nose.y(), 20.0)
            view = window._scene.getViewBox()
            self.assertLess(view.mapViewToScene(nose).y(),
                            view.mapViewToScene(QPointF(10, 20)).y())
            self.assertEqual(window._driver_inputs._throttle[0].value(), 75)
            self.assertEqual(window._driver_inputs._brake[0].value(), 25)
            self.assertEqual(window._driver_inputs.angle.text(), "+270.0°")
            wheel = window._driver_inputs.wheel
            wheel_image = wheel.grab().toImage()
            scale = min(wheel_image.width(), wheel_image.height()) / 108
            top_marker = wheel_image.pixelColor(
                round(wheel_image.width() / 2 + 42 * scale), wheel_image.height() // 2
            )
            self.assertEqual(top_marker.name(), "#63c9f1")
            self.assertEqual([label.text() for label in window._dynamics_values], ["2.00", "-90.00", "1.00", "-1.00"])
            self.assertEqual(window._speed_value.text(), "36.0")
            self.assertEqual(window._rpm_value.text(), "600")
            self.assertEqual(window.findChildren(type(window._scene)), [window._scene])
            self.assertFalse(any(
                label.text().startswith(("Wheel 1", "Wheel 2", "Wheel 3", "Wheel 4"))
                for label in window.findChildren(type(window._speed_value))
            ))
            app.processEvents()
            window._refresh()
            self.assertFalse(window._scene._marker.isVisible())
        finally:
            window.close()
