from csv import DictReader
from math import cos, pi, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from fmpy.fmi1 import FMICallException

from communication.messages import decode_telemetry, encode_state
from communication.opponent_control import FMU_WAITING, RESET_ATTEMPT, RESET_FAILED, opponent_pose_keys
from configuration import CollisionConfig, GearControllerConfig, OpponentConfig, OpponentsConfig, PlanarPose
from controllers.factory import CombinedController
from controllers.longitudinal import AutomaticGearController
from models.model import CollisionBox, ExternalResources, FMUInput
from scenarios.opponents import OpponentTrajectory
from scenarios.projection import TrackProjection
from scenarios.track import TrackData
from simulator import vehicle_run


DT = .02


def reference(points, yaw=None):
    x, y = np.asarray(points, dtype=float).T
    return TrackData(x, y, x, y, x, y, yaw=None if yaw is None else np.asarray(yaw))


class PositionResetTests(TestCase):
    def test_station_hint_selects_local_branch_and_missing_hint_uses_global_nearest(self):
        track = reference([(0, 0), (100, 0), (100, 4), (0, 4), (0, 0)])
        project = TrackProjection(track)
        local = project.reset_pose(45, 3.9, s_hint=45)
        global_pose = project.reset_pose(45, 3.9, s_hint=float("nan"))
        self.assertEqual((local.x, local.y, local.yaw), (45, 0, 0))
        self.assertEqual((global_pose.x, global_pose.y, global_pose.yaw), (45, 4, -pi))
        self.assertEqual(project.reset_pose(45, 3.9, s_hint=999, fallback_s=45), local)
        self.assertEqual(project.reset_pose(-1, 1, s_hint=0).y, 1)  # closed seam
        self.assertAlmostEqual(TrackProjection(reference([(0, 0), (20, 0)], [.1, .3])).reset_pose(10, 5).yaw,
                               .2)

    def test_remote_controller_resets_only_when_the_generation_changes(self):
        from dataclasses import replace

        from communication.controller_server import ControllerServer
        from controllers import VehicleCommand
        from simulator.simulation_engine import VehicleState

        controller = Mock(compute=Mock(return_value=VehicleCommand(0, 0, 0)))
        sample = VehicleState(0, 0, 0, 1, (0,) * 4)
        packets = [
            encode_state(replace(sample, sim_time=i, reset_generation=generation))
            for i, generation in enumerate((None, None, 1, 1, 2))
        ]
        with patch("communication.controller_server.zmq.Context") as context:
            server = ControllerServer(controller, "tcp://127.0.0.1:*")
            socket = context.instance.return_value.socket.return_value
            socket.recv.side_effect = packets
            try:
                for _ in packets:
                    server.serve_once()
            finally:
                server.close()
        self.assertEqual(controller.reset.call_count, 2)
        self.assertEqual(controller.compute.call_count, 5)
        self.assertEqual([call.args[1].reset_generation for call in controller.compute.call_args_list],
                         [None, None, 1, 1, 2])

    def simulate(self, pose, requests, *, fail=False, opponents=(), crg=None):
        track = reference([(0, 0), (100, 0)])
        box = CollisionBox(4, 2)
        collision = CollisionConfig(
            enabled=bool(opponents), stiffness=1000, damping=0,
            opponents=OpponentsConfig(enabled=bool(opponents), vehicles=opponents),
        )
        model = SimpleNamespace(
            fmu_path="test.fmu", external_resources=ExternalResources(), crg=crg,
            collision_box=box, fmu_inputs=(
                *(FMUInput(name, "Real", 7) for name in vehicle_run.COLLISION_PORTS),
                FMUInput("gear", "Integer", 3, "gear"),
            ),
        )
        if crg is not None:
            model.crg_calibration = SimpleNamespace(parameters={
                "s": "vehicle.s_start", "w": "vehicle.w_start", "yaw": "vehicle.motion.yaw_start",
                "height": "h", "pitch": "p", "roll": "r", "velocity": "v", "gear": "g",
            })
        fmu = Mock()
        lateral = Mock(compute=Mock(return_value=0.0))
        longitudinal = Mock(compute=Mock(return_value=(0.0, 0.0)))
        gears = AutomaticGearController(GearControllerConfig(enabled=True))
        controller = CombinedController(lateral, longitudinal, gears)
        control = Mock(receive=Mock(side_effect=lambda enabled: enabled), take_reset=Mock(side_effect=requests))
        samples = []
        current_pose = pose
        fresh = False

        def read(names):
            x, y, yaw, roll = current_pose
            values = dict.fromkeys(vehicle_run._COLLISION_STATE, 0.0)
            values.update(zip(vehicle_run._COM_POSITION, (x, y, .3 if fresh else .6), strict=True))
            values[vehicle_run.state_variables["yaw_matrix"][0]] = cos(yaw)
            values[vehicle_run.state_variables["yaw_matrix"][1]] = sin(yaw)
            values[vehicle_run._POSE_3D[vehicle_run.POSE_ROTATION[-1]]] = cos(roll)
            values[vehicle_run.state_variables["engine_speed"]] = 900
            values[vehicle_run.state_variables["current_gear"]] = 1 if fresh else 4
            values[vehicle_run.state_variables["longitudinal_velocity"]] = 0 if fresh else 9
            values["S_ego"] = x
            return {name: values.get(name, 0.0) for name in names}

        def initialize(time, stop, parameters, inputs, *, recovering):
            nonlocal current_pose, fresh
            if fail and fmu.reinitialize.call_count == 1:
                raise RuntimeError("initialization failure")
            current_pose = (parameters["vehicle.s_start"], parameters["vehicle.w_start"],
                            parameters["vehicle.motion.yaw_start"], 0)
            fresh = True

        fmu.get_outputs.side_effect = read
        fmu.reinitialize.side_effect = initialize
        fmu.step.side_effect = ([FMICallException("fmi2DoStep", 3)] if fail else []) + [.1] * 4
        with (TemporaryDirectory() as directory,
              patch.object(vehicle_run, "FMUWrapper", return_value=fmu),
              patch.object(vehicle_run, "load_model", return_value=model),
              patch("simulator.simulation_engine.sleep")):
            path = Path(directory) / "run.csv"
            vehicle_run.run_vehicle(
                controller, path, model_file="model.yaml", duration=4 * DT,
                initial_pose=PlanarPose(8, 0, 0) if crg is not None else None,
                fmu_step=DT, controller_period=DT, track=track, collision=collision,
                tracking_projection=TrackProjection(track), opponent_control=control, enable_position_reset=True,
                publish_pose_3d=True,
                telemetry_callback=lambda state, **extras: samples.append(
                    decode_telemetry(encode_state(state, **extras))),
            )
            with path.open() as stream:
                times = [float(row["t [s]"]) for row in DictReader(stream)]
        self.assertEqual(times, [i * DT for i in range(5)])
        self.assertEqual(lateral.reset.call_count, 1 if fail else 2)
        self.assertEqual(longitudinal.reset.call_count, lateral.reset.call_count)
        return fmu, samples, OpponentTrajectory(track, box)

    def test_crg_startup_and_recovery_use_one_converter_only_at_restarts(self):
        params = {"vehicle.s_start": 8., "vehicle.w_start": 0., "vehicle.motion.yaw_start": 0.,
                  "h": .03, "p": .01, "r": -.02}
        with patch("simulator.crg.Initializer") as factory:
            convert = factory.return_value.__enter__.return_value
            convert.side_effect = lambda _: params.copy()
            fmu, _, _ = self.simulate((8, 1, 0, 0), [False, True, True, False, False, False],
                                      fail=True, crg=object())
            factory.assert_called_once()
            factory.return_value.__exit__.assert_called_once()
            self.assertEqual(convert.call_count, 3)
            for call in convert.call_args_list:
                self.assertEqual(call.args[0], PlanarPose(8, 0, 0))
            for call in fmu.reinitialize.call_args_list:
                self.assertEqual(call.args[2], {**params, "v": 0., "g": 1})
                self.assertTrue(call.kwargs["recovering"])

    def test_repeated_reset_during_normal_outside_wrong_way_and_overturned_driving(self):
        cases = {
            "normal": (8, 0, .1, 0),
            "outside": (8, 20, .1, 0),
            "wrong way": (8, 0, pi, 0),
            "overturned": (8, 0, .1, pi),
        }
        ghosts = (OpponentConfig("A", 30, 2, 1), OpponentConfig("B", 50, 5, -2))
        for name, pose in cases.items():
            with self.subTest(name=name):
                fmu, samples, trajectory = self.simulate(pose, [False, False, True, True], opponents=ghosts)
                self.assertEqual([sample.reset_generation for sample in samples], [None, None, 1, 2, 2])
                self.assertEqual([call.args[0]["gear"] for call in fmu.set_inputs.call_args_list], [1, 5, 1, 1])
                for index, call in enumerate(fmu.reinitialize.call_args_list, start=2):
                    time, end, parameters, inputs = call.args
                    self.assertEqual((time, end), (index * DT, 4 * DT))
                    self.assertEqual(parameters, {"vehicle.s_start": 8, "vehicle.w_start": 0,
                                                  "vehicle.motion.yaw_start": 0, "vehicle.v_start": 0,
                                                  "vehicle.initialGear": 1})
                    self.assertEqual(inputs["gear"], 1)
                    self.assertTrue(all(inputs[name] == 0 for name in vehicle_run.COLLISION_PORTS))
                    self.assertEqual((samples[index].position_x, samples[index].position_y, samples[index].yaw),
                                     (8, 0, 0))
                    self.assertEqual(samples[index].longitudinal_velocity, 0)
                    self.assertEqual(samples[index].additional_signals[vehicle_run.POSE_ROTATION[-1]], 1)
                for sample in samples:
                    for index, ghost in enumerate(ghosts):
                        body = trajectory.body(ghost, sample.sim_time)
                        self.assertEqual(tuple(sample.additional_signals[key] for key in opponent_pose_keys(index)),
                                         (*body.center_of_mass, body.yaw))

    def test_collision_failure_failed_initialization_and_successful_retry(self):
        ghosts = (OpponentConfig("Contact", 11.5, 0, 0), OpponentConfig("Far", 50, 3, 1))
        fmu, samples, _ = self.simulate((8, 0, 0, 0), [False, True, True, False, False, False],
                                       fail=True, opponents=ghosts)
        self.assertEqual([call.args[0] for call in fmu.reinitialize.call_args_list], [0, 0])
        self.assertTrue(all(call.kwargs["recovering"] for call in fmu.reinitialize.call_args_list))
        stopped = [sample for sample in samples if sample.additional_signals[FMU_WAITING]]
        self.assertTrue(stopped)
        self.assertTrue(all(sample.sim_time == 0 for sample in stopped))
        self.assertTrue(any(sample.additional_signals[RESET_FAILED] for sample in stopped))
        self.assertTrue(any(sample.reset_generation == 1 and sample.additional_signals[RESET_ATTEMPT] == 2
                            for sample in samples))
        writes = fmu.set_inputs.call_args_list
        self.assertLess(writes[0].args[0]["collisionForces[1]"], 0)  # collision before failure
        self.assertTrue(all(writes[1].args[0][name] == 0 for name in vehicle_run.COLLISION_PORTS))
        self.assertLess(writes[2].args[0]["collisionForces[1]"], 0)  # fresh contact after recovery
