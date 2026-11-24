import json
from dataclasses import asdict, replace
from math import atan, pi, sqrt
from pathlib import Path
from queue import Queue
from tempfile import TemporaryDirectory
from threading import Event, Thread
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
import yaml

import run_simulator
from communication.controller_server import ControllerServer
from communication.remote_controller import RemoteController
from configuration import ControllerConfig, ScenarioConfig, load_config
from controllers import VehicleCommand
from controllers.factory import CombinedController, make_controller
from controllers.longitudinal import ProportionalSpeedController
from controllers.pure_pursuit import PurePursuitController
from models import ModelData
from models.model import MassProperties, ReferencePoints, SteeringParameters, TireParameters, VehicleGeometry
from scenarios import TrackData, load_track
from simulator.simulation_engine import VehicleState


MODEL = ModelData(
    "Synthetic", VehicleGeometry(3, 1, 2, 1.6, 1.6), MassProperties(1800, 1400, 2100),
    ReferencePoints((0, 0, 0), (-1, 0, 0), (0, 0, 0), (-3, 0, 0)),
    SteeringParameters(2, -3, 3), TireParameters(0.35),
)


def track_data(points):
    x, y = np.asarray(points, dtype=float).T
    return TrackData(x, y, x, y + 1, x, y - 1)


def state(x=0, y=0, yaw=0):
    return VehicleState(0, 1.5, 20.0, 2, (1, 2, 3, 4), yaw=yaw, rear_axle_x=x, rear_axle_y=y)


class PurePursuitTests(TestCase):
    def controller(self, points, model=MODEL, lookahead=4):
        return PurePursuitController(model, track_data(points), lookahead_distance=lookahead)

    def test_straight_uses_rear_axle_and_chassis_heading(self):
        controller = self.controller([(100, 10), (100, 20)])
        pose = replace(state(100, 10, pi / 2), position_x=110, position_y=50)
        self.assertAlmostEqual(controller.compute(0, pose), 0)

    def test_proportional_pedals_leave_lateral_control_independent(self):
        points = [(0, 0), (10, 10)]
        lateral = self.controller(points)
        controller = CombinedController(lateral, ProportionalSpeedController(5, 0.2, 0.1))
        original = lateral.compute(0, state())
        for speed, pedals in ((3, (0.4, 0.0)), (5, (0.0, 0.0)), (7, (0.0, 0.2))):
            command = controller.compute(0, replace(state(), longitudinal_velocity=speed))
            self.assertEqual((command.throttle, command.brake), pedals)
            self.assertEqual(command.steering, original)

    def test_turn_sign_circle_intersection_and_saturation(self):
        for side in (-1, 1):
            with self.subTest(side=side):
                points = [(0, 0), (10, side * 10)]
                steering = self.controller(points).compute(0, state())
                self.assertAlmostEqual(steering, side * 2 * atan(3 * sqrt(2) / 4))
                limited = replace(MODEL, steering=SteeringParameters(2, -0.4, 0.6))
                self.assertEqual(self.controller(points, limited).compute(0, state()),
                                 -0.4 if side < 0 else 0.6)

    def test_closed_track_wraps_past_duplicate_endpoint(self):
        points = [(0, 0), (10, 0), (10, 10), (0, 10), (0, 0)]
        pose = state(0, 9, -pi / 2)
        steering = self.controller(points).compute(0, pose)
        self.assertAlmostEqual(steering, 0)
        self.assertIsNone(self.controller(points[:-1]).compute(0, pose))
        self.assertEqual(self.controller([points[0], *points]).compute(0, pose), steering)

    def test_short_open_track_and_degenerate_target(self):
        controller = self.controller([(0, 0), (0, 0), (1, 0)])
        self.assertEqual(controller.compute(0, state()), 0)
        self.assertIsNone(controller.compute(0, state(1, 0)))
        self.assertIsNone(controller.compute(0, state(0, 0, pi)))

    def test_combined_controller_distinguishes_zero_steering_from_no_target(self):
        lateral = self.controller([(0, 0), (1, 0)])
        longitudinal = Mock(spec=ProportionalSpeedController)
        longitudinal.compute.return_value = (0.4, 0)
        controller = CombinedController(lateral, longitudinal)
        self.assertEqual(controller.compute(0, state(1, 0)), VehicleCommand(0, 0, 0))
        longitudinal.compute.assert_not_called()
        self.assertEqual(controller.compute(0, state()), VehicleCommand(0.4, 0, 0))
        longitudinal.compute.assert_called_once_with(1.5)

    def test_invalid_configuration_and_state(self):
        for value in (0, -1, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "lookahead_distance"):
                self.controller([(0, 0), (5, 0)], lookahead=value)
        with self.assertRaisesRegex(ValueError, "distinct"):
            self.controller([(0, 0), (0, 0)])
        with self.assertRaisesRegex(ValueError, "requires configured model and scenario"):
            make_controller(ControllerConfig(), scenario=ScenarioConfig(Path("unused.json")))
        controller = self.controller([(0, 0), (5, 0)])
        for pose in (None, replace(state(), rear_axle_x=None), replace(state(), yaw=float("nan"))):
            with self.subTest(pose=pose), self.assertRaisesRegex(ValueError, "rear axle"):
                controller.compute(0, pose)

    def test_local_startup_reuses_reference_track(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "model.yaml").write_text(yaml.safe_dump(asdict(MODEL)), encoding="utf-8")
            (folder / "track.json").write_text(json.dumps({
                "X": [0, 5], "Y": [0, 0], "Yaw": [0, 0],
                "Xl": [0, 5], "Yl": [1, 1], "Xr": [0, 5], "Yr": [-1, -1],
            }), encoding="utf-8")
            config = folder / "config.yaml"
            config.write_text(yaml.safe_dump({
                "controller": {"mode": "local"},
                "model": {"model_file": "model.yaml"},
                "scenario": {"track_file": "track.json"},
                "initial_pose": {"reference_index": 0},
            }), encoding="utf-8")
            with (
                patch("sys.argv", ["run_simulator.py", "--config", str(config)]),
                patch("run_simulator.load_track", wraps=load_track) as startup_loader,
                patch("controllers.factory.load_track") as factory_loader,
                patch("run_simulator.run_vehicle") as benchmark,
            ):
                run_simulator.main()
            startup_loader.assert_called_once()
            factory_loader.assert_not_called()
            self.assertIsInstance(benchmark.call_args.args[0], CombinedController)
            self.assertEqual(load_config(config).controller.lateral.lookahead_distance, 8)

    def test_local_and_remote_commands_match(self):
        points = [(0, 0), (10, 10)]
        local = CombinedController(self.controller(points), ProportionalSpeedController(2.5, 0.1, 0.1))
        hosted = CombinedController(self.controller(points), ProportionalSpeedController(2.5, 0.1, 0.1))
        ready, finished = Queue(), Event()

        def serve():
            server = ControllerServer(hosted, "tcp://127.0.0.1:*")
            try:
                ready.put(server.endpoint)
                server.serve_once()
                finished.wait(3)
            finally:
                server.close()

        thread = Thread(target=serve, daemon=True)
        thread.start()
        remote = RemoteController(ready.get(timeout=3))
        try:
            self.assertEqual(remote.compute(0, state()), local.compute(0, state()))
        finally:
            remote.close()
            finished.set()
            thread.join(3)
        self.assertFalse(thread.is_alive())
