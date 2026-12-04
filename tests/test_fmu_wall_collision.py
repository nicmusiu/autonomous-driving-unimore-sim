from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from collision_engine import CollisionLoads
from configuration import CollisionConfig
from controllers import VehicleCommand
from models.model import CollisionBox, FMUInput
from simulator import vehicle_run


class FMUWallCollisionTests(TestCase):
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
              patch.object(vehicle_run, "FMUWrapper", return_value=fmu) as wrapper,
              patch.object(vehicle_run, "load_model", return_value=model)):
            vehicle_run.run_vehicle(
                controller, Path(output) / "data.csv", archive="test.fmu", model_file="model.yaml",
                duration=0.003, fmu_step=0.001, controller_period=0.002, track=track,
                collision=CollisionConfig(enabled=enabled, stiffness=100, damping=10),
            )
        self.assertEqual(tuple(spec.default for spec in wrapper.call_args.kwargs["inputs"]), (0.0,) * 6)
        controller.compute.assert_called()
        self.assertEqual(controller.compute.call_count, 2)
        step_events = [call for call in fmu.mock_calls if call[0] in ("set_inputs", "step")]
        self.assertEqual([call[0] for call in step_events], ["set_inputs", "step"] * 3)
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
