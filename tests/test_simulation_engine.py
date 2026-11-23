from unittest import TestCase
from unittest.mock import Mock

import numpy as np

from controllers import BaseController, VehicleCommand
from simulator import FMUWrapper
from simulator.simulation_engine import SimulationEngine, VehicleState


class SimulationEngineTests(TestCase):
    def setUp(self):
        self.fmu = Mock(spec=FMUWrapper)
        self.controller = Mock(spec=BaseController)

    def make_engine(self, dt_fmu=0.001, dt_controller=0.003, **kwargs):
        return SimulationEngine(
            self.fmu,
            self.controller,
            dt_fmu=dt_fmu,
            dt_controller=dt_controller,
            state_variables={
                "longitudinal_velocity": "velocity",
                "engine_speed": "rpm",
                "current_gear": "gear",
                "wheel_angular_velocities": ("w1", "w2", "w3", "w4"),
            },
            output_names=("velocity",),
            **kwargs,
        )

    def test_controller_reads_current_state_and_holds_command_until_next_update(self):
        step_index = 0
        events = []

        def read(names):
            events.append(("read", step_index))
            values = {
                "velocity": 10.0 + step_index, "rpm": 50.0, "gear": 2,
                "w1": 1.0, "w2": 2.0, "w3": 3.0, "w4": 4.0,
            }
            return {name: values[name] for name in names}

        def compute(time, state):
            events.append(("compute", step_index))
            self.assertEqual(state, VehicleState(time, 10.0 + step_index, 50.0, 2, (1, 2, 3, 4)))
            return VehicleCommand(0.5, 0.0, time)

        def apply(inputs):
            events.append(("apply", step_index, inputs["steering"]))

        def step(dt):
            nonlocal step_index
            events.append(("step", step_index))
            step_index += 1
            return 0.25

        self.fmu.get_outputs.side_effect = read
        self.fmu.set_inputs.side_effect = apply
        self.fmu.step.side_effect = step
        self.controller.compute.side_effect = compute

        result = self.make_engine().run(0.0, 0.007)

        self.fmu.initialize.assert_called_once_with(0.0, 0.007)
        self.fmu.close.assert_called_once_with()
        self.assertEqual(self.fmu.step.call_count, 7)
        self.assertTrue(all(call.args == (0.001,) for call in self.fmu.step.call_args_list))
        self.assertEqual(
            [call.args[0] for call in self.controller.compute.call_args_list],
            [0.0, 0.003, 0.006],
        )
        expected_events = []
        for index in range(7):
            if index % 3 == 0:
                expected_events.extend([("read", index), ("compute", index)])
            expected_events.extend([
                ("apply", index, (index // 3) * 0.003),
                ("step", index),
                ("read", index + 1),
            ])
        self.assertEqual(events, expected_events)
        np.testing.assert_allclose(result.time_s, np.arange(1, 8) * 0.001)
        np.testing.assert_array_equal(result.tat_ms, np.full(7, 0.25))
        np.testing.assert_array_equal(result.outputs["velocity"], np.arange(11, 18))

    def test_accepts_roundoff_and_rejects_incompatible_timesteps(self):
        self.make_engine(dt_fmu=0.1, dt_controller=0.3)
        for dt_fmu, dt_controller in [(0, 1), (float("nan"), 1), (1, 0), (1, 0.5), (1, 1.5)]:
            with self.subTest(dt_fmu=dt_fmu, dt_controller=dt_controller):
                with self.assertRaises(ValueError):
                    self.make_engine(dt_fmu, dt_controller)
        with self.assertRaisesRegex(ValueError, "Simulation duration"):
            self.make_engine().run(0.0, 0.0015)
        self.fmu.initialize.assert_not_called()

    def test_telemetry_uses_its_own_grid_and_current_state(self):
        telemetry = Mock()
        self.fmu.step.return_value = 0.25
        self.fmu.get_outputs.side_effect = lambda names: dict.fromkeys(names, self.fmu.step.call_count)
        self.controller.compute.return_value = VehicleCommand(1.0, 0.0, 0.0)
        self.make_engine(telemetry_callback=telemetry, dt_telemetry=0.002).run(1.0, 1.006)

        samples = [call.args[0] for call in telemetry.call_args_list]
        self.assertEqual([state.sim_time for state in samples], [1.0, 1.002, 1.004, 1.006])
        self.assertEqual([state.longitudinal_velocity for state in samples], [0, 2, 4, 6])
        self.assertEqual([call.args[0] for call in self.controller.compute.call_args_list], [1.0, 1.003])
        self.assertEqual(self.fmu.step.call_count, 6)

    def test_telemetry_requires_a_callback_and_an_aligned_period(self):
        with self.assertRaisesRegex(ValueError, "dt_telemetry"):
            self.make_engine(telemetry_callback=Mock(), dt_telemetry=0.0015)
        with self.assertRaisesRegex(ValueError, "together"):
            self.make_engine(dt_telemetry=0.002)
        with self.assertRaisesRegex(ValueError, "together"):
            self.make_engine(telemetry_callback=Mock())

    def test_closes_fmu_after_initialization_failure(self):
        self.fmu.initialize.side_effect = RuntimeError("initialization failed")
        with self.assertRaisesRegex(RuntimeError, "initialization failed"):
            self.make_engine().run(0.0, 0.003)
        self.fmu.close.assert_called_once_with()

    def test_closes_fmu_after_step_failure(self):
        self.fmu.get_outputs.return_value = dict.fromkeys(
            ("velocity", "rpm", "gear", "w1", "w2", "w3", "w4"), 0
        )
        self.controller.compute.return_value = VehicleCommand(0.0, 0.0, 0.0)
        self.fmu.step.side_effect = RuntimeError("step failed")
        with self.assertRaisesRegex(RuntimeError, "step failed"):
            self.make_engine().run(0.0, 0.003)
        self.fmu.close.assert_called_once_with()
