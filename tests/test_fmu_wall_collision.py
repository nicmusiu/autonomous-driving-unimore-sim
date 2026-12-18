from itertools import product
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from collision_engine import CollisionLoads
from configuration import CollisionConfig, OpponentConfig, OpponentsConfig
from controllers import VehicleCommand
from models.model import CollisionBox, ExternalResources, FMUInput
from scenarios.collision_walls import CollisionWalls, WallGeometry
from simulator import fmu_wrapper, vehicle_run


class FMUWallCollisionTests(TestCase):
    def test_collision_mappings_and_fmu_ports(self):
        for enabled, mapped, present in product((False, True), (0, 5, 6), (0, 5, 6)):
            with self.subTest(enabled=enabled, mapped=mapped, present=present):
                self._run_port_case(enabled, mapped, present)

    def _run_port_case(self, enabled, mapped, present):
        ports = vehicle_run.COLLISION_PORTS
        model = SimpleNamespace(
            fmu_path="test.fmu", external_resources=ExternalResources(), crg=None,
            collision_box=None,
            fmu_inputs=(FMUInput("throttle", "Real", 0, "throttle"),
                        *(FMUInput(name, "Real", 7) for name in ports[:mapped])),
        )
        variables = [SimpleNamespace(name=name, type="Real", causality="input", valueReference=i)
                     for i, name in enumerate(("throttle", *ports[:present]))]
        description = SimpleNamespace(fmiVersion="2.0", modelVariables=variables, guid="test",
                                      coSimulation=SimpleNamespace(modelIdentifier="test"))
        opponents = OpponentsConfig(enabled=True, vehicles=(OpponentConfig("ghost", 0, 1, 0),))
        collision = CollisionConfig(enabled=enabled, opponents=OpponentsConfig() if enabled else opponents)
        controller = Mock(compute=Mock(return_value=VehicleCommand(.25, 0, 0)))
        with (TemporaryDirectory() as output,
              patch.object(vehicle_run, "load_model", return_value=model),
              patch.object(fmu_wrapper, "read_model_description", return_value=description),
              patch.object(fmu_wrapper, "extract"),
              patch.object(fmu_wrapper, "FMU2Slave") as slave,
              patch.object(fmu_wrapper.FMUWrapper, "get_outputs", side_effect=lambda names: dict.fromkeys(names, 0)),
              patch.object(CollisionWalls, "from_track", return_value=None) as walls,
              patch.object(vehicle_run, "OpponentTrajectory") as trajectory,
              patch.object(vehicle_run, "_collision_inputs") as response):
            def run():
                vehicle_run.run_vehicle(
                    controller, Path(output) / "data.csv", model_file="model.yaml",
                    duration=.002, fmu_step=.001, controller_period=.001, collision=collision,
                )

            if enabled and min(mapped, present) < 6:
                with self.assertRaisesRegex(ValueError, r"Collision response.*collisionTorques\[3\]"):
                    run()
                slave.assert_not_called()
                return
            run()
            if not enabled:
                walls.assert_not_called()
                trajectory.assert_not_called()
                response.assert_not_called()
            writes = slave.return_value.setReal.call_args_list
            self.assertEqual(len(writes), 3)
            for index, write in enumerate(writes):
                expected = {0: .25 if index else 0}
                if enabled or index == 0:
                    expected.update(dict.fromkeys(range(1, present + 1), 0))
                self.assertEqual(dict(zip(*write.args, strict=True)), expected)

    def test_disabled_walls_still_have_drawable_geometry(self):
        track = SimpleNamespace(hard_left=None, hard_right=([0, 4, 4, 0], [0, 0, 4, 4]))
        collision = CollisionConfig(enabled=False)
        self.assertEqual(len(WallGeometry.from_track(track, collision).polygons), 4)
        self.assertIsNone(CollisionWalls.from_track(track, collision))

    def test_contact_height_generates_roll_and_pitch_with_full_actuator_lever(self):
        values = dict.fromkeys(vehicle_run._COLLISION_STATE, 0.0)
        values[vehicle_run.state_variables["yaw_matrix"][1]] = 1.0
        values[vehicle_run._COM_POSITION[2]] = 0.5
        values[vehicle_run._ACTUATOR_POSITION[2]] = 0.6
        contacts = (CollisionLoads(force_a=(-8, 0), moment_a=7),
                    CollisionLoads(force_a=(0, 4), moment_a=-3))
        walls = Mock(resolve_groups=Mock(return_value=(contacts,)))
        for height, expected in ((0.0, (0.2, 0.4)), (-0.15, (0.5, 1.0))):
            with self.subTest(height=height):
                loads = vehicle_run._collision_inputs(values, CollisionBox(1, 1), walls, height)
                self.assertEqual(walls.resolve_groups.call_args.args[0].yaw, pi / 2)
                self.assertEqual(tuple(loads.values())[:3], (-4, 2, 0))
                self.assertAlmostEqual(loads["collisionTorques[1]"], expected[0])
                self.assertAlmostEqual(loads["collisionTorques[2]"], expected[1])
                self.assertEqual(loads["collisionTorques[3]"], 2)
        # A world -X wall reaction points left for a vehicle heading along +Y.
        walls.resolve_groups.return_value = ((contacts[0],),)
        values[vehicle_run._ACTUATOR_POSITION[2]] = values[vehicle_run._COM_POSITION[2]]
        loads = vehicle_run._collision_inputs(values, CollisionBox(1, 1), walls, -0.15)
        self.assertAlmostEqual(loads["collisionTorques[2]"], 1.2)  # world +Y is the vehicle roll axis

    def test_only_positive_loads_contribute_to_average_before_moment_translation(self):
        values = dict.fromkeys(vehicle_run._COLLISION_STATE, 0.0)
        values[vehicle_run.state_variables["yaw_matrix"][0]] = 1.0
        values[vehicle_run._ACTUATOR_POSITION[0]] = -2.0
        values[vehicle_run._ACTUATOR_POSITION[1]] = 1.0
        first = CollisionLoads(force_a=(-8, 0), moment_a=7)
        second = CollisionLoads(force_a=(0, 4), moment_a=-3)
        empty = CollisionLoads()
        for contacts, expected in (
            ((empty,), (0, 0, 0, 0, 0, 0)),
            ((first, empty), (-8, 0, 0, 0, 0, -1)),
            ((first, empty, second), (-4, 2, 0, 0, 0, 2)),
        ):
            with self.subTest(contacts=contacts):
                active = tuple(load for load in contacts if load.force_a != (0.0, 0.0))
                walls = Mock(resolve_groups=Mock(return_value=(active,) if active else ()))
                inputs = vehicle_run._collision_inputs(values, CollisionBox(1, 1), walls)
                self.assertEqual(tuple(inputs.values()), expected)

    def test_loads_are_computed_before_each_step_and_clear_on_separation(self):
        for enabled, has_wall in ((True, True), (False, True), (True, False)):
            with self.subTest(enabled=enabled, has_wall=has_wall):
                self._run_wall_case(enabled, has_wall)

    def _run_wall_case(self, enabled, has_wall):
        bindings = vehicle_run.COLLISION_PORTS
        model = SimpleNamespace(
            fmu_path="test.fmu", external_resources=ExternalResources(), crg=None,
            collision_box=CollisionBox(1, 1),
            fmu_inputs=tuple(FMUInput(name, "Real", 1.0) for name in bindings),
        )
        right = [0, 4, 4, 0], [0, 0, 4, 4]
        track = SimpleNamespace(x_right=right[0], y_right=right[1],
                                hard_left=None, hard_right=right if has_wall else None)
        active = enabled and has_wall
        controller = Mock(compute=Mock(return_value=VehicleCommand(0, 0, 0)))
        fmu = Mock()
        fmu.step.return_value = 0.1
        sensor = vehicle_run._SENSOR_FRAME

        def read_outputs(names):
            y = 0.25 if fmu.step.call_count == 0 else 2
            known = {
                "totalMass.r_cm_0[1]": 2, "totalMass.r_cm_0[2]": y,
                f"{sensor}.r_0[1]": 1, f"{sensor}.r_0[2]": y,
                f"{sensor}.R.T[1,2]": 1, f"{sensor}.R.T[2,1]": -1, f"{sensor}.R.T[3,3]": 1,
                f"{sensor}.R.w[3]": 2,
                f"{vehicle_run._VELOCITY_SENSOR}.v[1]": -3,
                vehicle_run._ACTUATOR_POSITION[0]: 1.5,
                vehicle_run._ACTUATOR_POSITION[1]: y,
                vehicle_run.state_variables["yaw_matrix"][1]: 1,
            }
            return {name: known.get(name, 0.0) for name in names}

        fmu.get_outputs.side_effect = read_outputs
        with (TemporaryDirectory() as output,
              patch.object(vehicle_run, "FMUWrapper", return_value=fmu),
              patch.object(vehicle_run, "load_model", return_value=model)):
            vehicle_run.run_vehicle(
                controller, Path(output) / "data.csv", model_file="model.yaml",
                duration=0.003, fmu_step=0.001, controller_period=0.002, track=track,
                collision=CollisionConfig(enabled=enabled, stiffness=100, damping=10),
            )
        self.assertEqual(tuple(spec.default for spec in fmu.configure_inputs.call_args.args[0]), (0.0,) * 6)
        controller.compute.assert_called()
        self.assertEqual(controller.compute.call_count, 2)
        step_events = [call for call in fmu.mock_calls if call[0] in ("set_inputs", "step")]
        self.assertEqual([call[0] for call in step_events], ["set_inputs", "step"] * 3)
        if not enabled:
            self.assertTrue(all(not event.args[0] for event in step_events[::2]))
            return
        first = (0, 35, 0, 0, 0, 17.5) if active else (0,) * 6
        for event, expected in zip(step_events[::2], (first, (0,) * 6, (0,) * 6), strict=True):
            for name, value in zip(bindings, expected, strict=True):
                self.assertAlmostEqual(event.args[0][name], value)
        reads = [call.args[0] for call in fmu.get_outputs.call_args_list]
        if active:
            self.assertEqual(reads[1], vehicle_run._COLLISION_STATE)
            self.assertEqual(len(reads), 3)
        else:
            self.assertEqual(len(reads), 2)
