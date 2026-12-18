from dataclasses import replace
from math import pi, remainder, tau
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from collision_engine import CollisionLoads, RectangleBody
from configuration import CollisionConfig, OpponentConfig, OpponentsConfig, load_config
from controllers import VehicleCommand
from models.model import CollisionBox, ExternalResources, FMUInput
from scenarios.opponents import OpponentTrajectory
from simulator import vehicle_run


BOX = CollisionBox(4, 2)
GHOST = OpponentConfig("Ghost", 3.5, 6, 0)
SETTINGS = dict(stiffness=100, damping=10, friction_coefficient=0.5, friction_velocity_epsilon=0.1)


def track(x, y):
    return SimpleNamespace(x=np.array(x), y=np.array(y), hard_left=None, hard_right=None)


def outputs(speed=10):
    values = dict.fromkeys(vehicle_run._COLLISION_STATE, 0.0)
    values[vehicle_run.state_variables["yaw_matrix"][0]] = 1.0
    values[vehicle_run._SENSOR_VELOCITY[0]] = speed
    for axis in (1, 2, 3):
        values[f"{vehicle_run._SENSOR_FRAME}.R.T[{axis},{axis}]"] = 1.0
    return values


class OpponentTests(TestCase):
    def test_opponents_without_collision_file_and_conflicting_sources(self):
        with TemporaryDirectory() as root:
            config = Path(root) / "simulation.yaml"
            config.write_text("opponents: {enabled: true}\n")
            self.assertTrue(load_config(config).collision.opponents.enabled)
            config.with_name("contact.yaml").write_text("opponents: {enabled: false}\n")
            config.write_text("collision_file: contact.yaml\nopponents: {enabled: true}\n")
            with self.assertRaisesRegex(ValueError, "Define opponents only"):
                load_config(config)

    def test_external_configuration_and_invalid_entries(self):
        with TemporaryDirectory() as root:
            config = Path(root) / "simulation.yaml"
            config.write_text("collision_file: contact.yaml\n")
            collision = config.with_name("contact.yaml")
            entry = "{name: Ghost, initial_s: 3.5, speed: 6, lateral_offset: 0}"
            prefix = "enabled: true\nopponents:\n  enabled: false\n  vehicles: "
            collision.write_text(prefix + f"[{entry}]\n")
            loaded = load_config(config)
            self.assertTrue(loaded.collision.enabled)
            self.assertFalse(loaded.collision.opponents.enabled)
            self.assertEqual(loaded.collision.opponents.vehicles, (GHOST,))
            for invalid in (
                f"[{entry}, {entry}]", f"[{entry[:-1]}, width: 2}}]",
                "[{name: Ghost}]", f"[{entry.replace('speed: 6', 'speed: -1')}]",
            ):
                with self.subTest(invalid=invalid):
                    collision.write_text(prefix + invalid)
                    with self.assertRaises(ValueError):
                        load_config(config)

    def test_straight_open_track_end_and_closed_track_reset(self):
        trajectory = OpponentTrajectory(track([0, 20], [0, 0]), BOX)
        ghost = replace(GHOST, lateral_offset=0.75)
        body = trajectory.body(ghost, 0.5)
        self.assertEqual(body.center_of_mass, (6.5, .75))
        self.assertEqual((body.velocity, body.yaw, body.yaw_rate), ((6, 0), 0, 0))
        self.assertEqual(trajectory.body(ghost, 10).center_of_mass, (20, .75))
        self.assertEqual(trajectory.body(ghost, 10).velocity, (0, 0))

        closed = OpponentTrajectory(track([0, 10, 10, 0, 0], [0, 0, 10, 10, 0]), BOX)
        start = closed.body(ghost, 0)
        wrapped = closed.body(ghost, closed.length / ghost.speed)
        np.testing.assert_allclose(wrapped.center_of_mass, start.center_of_mass)
        np.testing.assert_allclose(wrapped.velocity, start.velocity)
        self.assertEqual(closed.body(ghost, 0), start)

    def test_curved_offset_velocity_and_yaw_rate_match_pose_derivatives(self):
        trajectory = OpponentTrajectory(track([0, 10, 10, 0, 0], [0, 0, 10, 10, 0]), BOX)
        ghost = replace(GHOST, lateral_offset=1)
        time, h = .2, 1e-5
        a, b = trajectory.body(ghost, time - h), trajectory.body(ghost, time + h)
        center = trajectory.body(ghost, time)
        np.testing.assert_allclose((np.array(b.center_of_mass) - a.center_of_mass) / (2 * h),
                                   center.velocity, rtol=1e-8)
        self.assertAlmostEqual(remainder(b.yaw - a.yaw, tau) / (2 * h), center.yaw_rate)

    def loads(self, *bodies, walls=None, height=0):
        return np.array(tuple(vehicle_run._collision_inputs(
            outputs(), BOX, walls, height, opponents=bodies, contact_settings=SETTINGS,
        ).values()))

    def test_rear_end_and_equal_speed(self):
        motion = OpponentTrajectory(track([0, 20], [0, 0]), BOX)
        closing = motion.body(GHOST, 0)
        equal_speed = motion.body(replace(GHOST, speed=10), 0)
        np.testing.assert_allclose(self.loads(closing), [-90, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(self.loads(equal_speed), [-50, 0, 0, 0, 0, 0])

    def test_side_contact_friction_and_oblique_rotation(self):
        parallel = RectangleBody((0, 1.75), 4, 2, velocity=(6, 0))
        np.testing.assert_allclose(self.loads(parallel)[:3], [-12.5, -25, 0])
        oblique = RectangleBody((3, 0.6), 4, 2, yaw=pi / 6, velocity=(5, 3), yaw_rate=0.8)
        loads = self.loads(oblique)
        self.assertLess(loads[0], 0)
        self.assertNotEqual(loads[1], 0)
        self.assertNotEqual(loads[5], 0)
        self.assertFalse(np.allclose(loads, self.loads(replace(oblique, yaw_rate=0))))

    def test_wall_average_and_distinct_opponent_loads_sum(self):
        walls = Mock(resolve_groups=Mock(return_value=(
            (CollisionLoads(force_a=(0, 30), moment_a=7), CollisionLoads(force_a=(0, 10), moment_a=1)),
            (CollisionLoads(force_a=(10, 0), moment_a=2),),
        )))
        front = RectangleBody((3.5, 0), 4, 2, velocity=(6, 0))
        side = RectangleBody((0, 1.75), 4, 2, velocity=(6, 0))
        single = self.loads(front, height=-.12) + self.loads(side, height=-.12)
        wall = self.loads(walls=walls, height=-.12)
        np.testing.assert_allclose(wall, (10, 20, 0, 2.4, -1.2, 6))
        np.testing.assert_allclose(self.loads(front, side, walls=walls, height=-.12), single + wall)

    def test_runtime_changes_apply_per_fmu_step_and_disabled_matches_baseline(self):
        bindings = vehicle_run.COLLISION_PORTS
        model = SimpleNamespace(
            fmu_path="test.fmu", external_resources=ExternalResources(), crg=None,
            collision_box=BOX, fmu_inputs=tuple(FMUInput(n, "Real", 0) for n in bindings))
        scenario = track([0, 20], [0, 0])
        scenario.hard_right = ([0, 20, 20, 0], [-.75, -.75, 4, 4])

        def run(path, opponents, control):
            fmu = Mock()
            fmu.step.return_value = .1
            fmu.get_outputs.side_effect = lambda names: {name: outputs().get(name, 0) for name in names}
            controller = Mock(compute=Mock(return_value=VehicleCommand(0.1, 0, 0)))
            publisher = Mock()
            with (patch.object(vehicle_run, "FMUWrapper", return_value=fmu),
                  patch.object(vehicle_run, "load_model", return_value=model)):
                vehicle_run.run_vehicle(
                    controller, path, model_file="model.yaml", duration=.003,
                    fmu_step=.001, controller_period=.001, track=scenario, opponent_control=control,
                    collision=CollisionConfig(enabled=True, opponents=opponents, **SETTINGS),
                    telemetry_callback=publisher,
                )
            return fmu.set_inputs.call_args_list, path.read_bytes(), publisher.call_args_list

        with TemporaryDirectory() as root:
            path = Path(root) / "run.csv"
            baseline, csv, _ = run(path, OpponentsConfig(), None)
            control = Mock(receive=Mock(side_effect=[False, True, False]))
            toggled, toggled_csv, telemetry = run(path, OpponentsConfig(vehicles=(GHOST,)), control)
            self.assertEqual(toggled[0], baseline[0])
            self.assertEqual(toggled[2], baseline[2])
            self.assertLess(toggled[1].args[0][bindings[0]], baseline[1].args[0][bindings[0]])
            self.assertEqual(toggled_csv, csv)
            self.assertFalse(telemetry[-1].kwargs["additional_signals"]["opponents.enabled"])
            self.assertNotIn("opponents.0.x", telemetry[-1].kwargs["additional_signals"])

    def test_adjacent_wall_segments_group_across_seam_and_separate_boundaries_sum(self):
        from scenarios.collision_walls import CollisionWalls

        walls = CollisionWalls([0, 4, 4, 0], [0, 0, 4, 4], x_left=[0, 4, 4, 0], y_left=[1, 1, 5, 5])
        first = CollisionLoads(force_a=(1, 0))
        second = CollisionLoads(force_a=(2, 0))
        third = CollisionLoads(force_a=(3, 0))
        fourth = CollisionLoads(force_a=(4, 0))
        with patch.object(walls, "_contact_loads", return_value=[
            (0, first), (1, CollisionLoads()), (2, second), (3, third), (4, fourth),
        ]):
            groups = walls.resolve_groups(RectangleBody((0, 0), 4, 2))
        self.assertEqual(groups, [[first, second, third], [fourth]])

    def test_three_configured_opponents_each_reach_collision_and_telemetry_after_toggle(self):
        from math import cos, sin

        from communication.messages import decode_telemetry, encode_state
        from communication.opponent_control import OPPONENTS_ENABLED, opponent_pose_keys

        dt = .02
        scenario = track([0, 15, 25, 30, 45], [0, 0, 10, 25, 30])
        configured = (
            OpponentConfig("A", 8, 2, -1),
            OpponentConfig("B", 24, 4, .5),
            OpponentConfig("C", 43, 7, 1.5),
        )
        fmu = Mock()
        fmu.step.return_value = .1
        controller = Mock(compute=Mock(return_value=VehicleCommand(0, 0, 0)))
        model = SimpleNamespace(
            fmu_path="test.fmu", external_resources=ExternalResources(), crg=None,
            collision_box=BOX,
            fmu_inputs=tuple(FMUInput(name, "Real", 0) for name in vehicle_run.COLLISION_PORTS),
        )
        control = Mock(receive=Mock(side_effect=[True] * 3 + [False] * 3 + [True] * 3))
        received = []
        trajectory = OpponentTrajectory(scenario, BOX)
        solver_trajectory = Mock(wraps=trajectory)

        def read_outputs(names):
            index = fmu.step.call_count
            target = trajectory.body(configured[index % 3], index * dt)
            x, y = target.center_of_mass
            dx, dy = cos(target.yaw), sin(target.yaw)
            values = outputs(speed=0)
            values.update(zip(vehicle_run._COM_POSITION, (x + 3.5 * dx, y + 3.5 * dy, 0), strict=True))
            values.update(zip(vehicle_run.state_variables["yaw_matrix"], (dx, dy), strict=True))
            return {name: values.get(name, 0) for name in names}

        def publish(state, *, additional_signals):
            received.append(decode_telemetry(encode_state(state, additional_signals=additional_signals)))

        fmu.get_outputs.side_effect = read_outputs
        with TemporaryDirectory() as root:
            directory = Path(root)
            simulation = directory / "simulation.yaml"
            (directory / "collision.yaml").write_text("enabled: true\n")
            entries = "".join(
                f"    - {{name: {p.name}, initial_s: {p.initial_s}, speed: {p.speed}, "
                f"lateral_offset: {p.lateral_offset}}}\n"
                for p in configured
            )
            simulation.write_text("collision_file: collision.yaml\nopponents:\n  enabled: true\n  vehicles:\n" + entries)
            collision = load_config(simulation).collision
            self.assertEqual(collision.opponents.vehicles, configured)
            with (patch.object(vehicle_run, "FMUWrapper", return_value=fmu),
                  patch.object(vehicle_run, "load_model", return_value=model),
                  patch.object(vehicle_run, "OpponentTrajectory", return_value=solver_trajectory),
                  patch.object(vehicle_run, "resolve_collision", wraps=vehicle_run.resolve_collision) as solve):
                vehicle_run.run_vehicle(
                    controller, directory / "run.csv", model_file="model.yaml",
                    duration=9 * dt, fmu_step=dt, controller_period=dt, track=scenario,
                    collision=collision, telemetry_callback=publish, opponent_control=control,
                )

        expected_times = [step * dt for step in (0, 1, 2, 6, 7, 8, 9) for _ in configured]
        self.assertEqual([call.args[1] for call in solver_trajectory.body.call_args_list], expected_times)
        self.assertEqual(solve.call_count, 18)
        calls = iter(solve.call_args_list)
        self.assertEqual(len(received), 10)
        for step, event in enumerate(fmu.set_inputs.call_args_list):
            with self.subTest(step=step):
                time = step * dt
                active = step < 3 or step >= 6
                self.assertAlmostEqual(received[step].sim_time, time)
                signals = received[step].additional_signals
                self.assertIs(signals[OPPONENTS_ENABLED], active)
                wrench = tuple(event.args[0][name] for name in vehicle_run.COLLISION_PORTS)
                if not active:
                    self.assertEqual(wrench, (0,) * 6)
                    self.assertEqual(signals, {OPPONENTS_ENABLED: False})
                    continue

                self.assertGreater(np.hypot(*wrench[:2]), 0)
                headings = set()
                for index, opponent in enumerate(configured):
                    ego, body = next(calls).args
                    expected = trajectory.body(opponent, time)
                    self.assertEqual(body, expected)
                    self.assertEqual(tuple(signals[key] for key in opponent_pose_keys(index)),
                                     (*expected.center_of_mass, expected.yaw))
                    headings.add(round(body.yaw, 3))
                    h = 1e-5
                    before = trajectory.body(opponent, time - h)
                    after = trajectory.body(opponent, time + h)
                    np.testing.assert_allclose(
                        (np.array(after.center_of_mass) - before.center_of_mass) / (2 * h),
                        body.velocity, atol=1e-7,
                    )
                    pair = vehicle_run.resolve_collision(
                        ego, body, stiffness=collision.stiffness, damping=collision.damping,
                    )
                    if index == step % 3:
                        self.assertIsNotNone(pair.contact)
                        np.testing.assert_allclose(wrench[:2], pair.force_a)
                    else:
                        self.assertIsNone(pair.contact)
                self.assertEqual(len(headings), 3)
