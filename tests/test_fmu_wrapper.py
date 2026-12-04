from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import call, patch

from models.model import FMUInput
from simulator import FMUWrapper


class FMUWrapperTests(TestCase):
    def setUp(self):
        module = "simulator.fmu_wrapper"
        types = ["Real", "Integer", "Enumeration", "Boolean", "String"]
        variables = [
            SimpleNamespace(name=kind, type=kind, valueReference=index, causality="input")
            for index, kind in enumerate(types, start=1)
        ]
        variables.append(
            SimpleNamespace(name="speed", type="Real", valueReference=6, causality="local")
        )
        variables.append(
            SimpleNamespace(name="wakeDistance[1]", type="Real", valueReference=7, causality="input")
        )
        for index, name in enumerate(
            ("vehicle.s_start", "vehicle.w_start", "vehicle.motion.yaw_start"), start=11
        ):
            variables.append(SimpleNamespace(
                name=name, type="Real", valueReference=index, causality="parameter",
                variability="fixed", initial=None,
            ))
        description = SimpleNamespace(
            fmiVersion="2.0",
            guid="guid",
            coSimulation=SimpleNamespace(modelIdentifier="vehicle"),
            modelVariables=variables,
        )
        self.enterContext(patch(f"{module}.read_model_description", return_value=description))
        self.extract = self.enterContext(patch(f"{module}.extract"))
        factory = self.enterContext(patch(f"{module}.FMU2Slave"))
        self.fmu = factory.return_value
        self.wrapper = FMUWrapper("vehicle.fmu")
        self.addCleanup(self.wrapper.close)

    def test_configured_defaults_are_batched_in_initialization_mode(self):
        wrapper = FMUWrapper("test.fmu", inputs=(
            FMUInput("Real", "Real", 0.0),
            FMUInput("Integer", "Integer", 1),
            FMUInput("wakeDistance[1]", "Real", 1000.0),
        ))
        self.addCleanup(wrapper.close)
        wrapper.initialize(0.0, 1.0)
        self.assertEqual(self.fmu.mock_calls, [
            call.instantiate(), call.setupExperiment(startTime=0.0, stopTime=1.0),
            call.enterInitializationMode(), call.setReal([1, 7], [0.0, 1000.0]),
            call.setInteger([2], [1]), call.exitInitializationMode(),
        ])
        wrapper.set_inputs({"Integer": 2})
        self.fmu.setInteger.assert_called_with([2], [2])
        self.fmu.setReal.assert_called_once()

    def test_invalid_input_metadata_fails_before_extraction(self):
        for name, kind, message in (
            ("wakeDistance[2]", "Real", "not found"),
            ("speed", "Real", "not an input"),
            ("Integer", "Real", "expects Integer"),
        ):
            with self.subTest(name=name):
                wrapper = FMUWrapper("test.fmu", inputs=(FMUInput(name, kind, 0),))
                with self.assertRaisesRegex(ValueError, message):
                    wrapper.initialize(0.0, 1.0)
        self.extract.assert_not_called()

    def test_reinitialize_frees_failed_instance_and_restarts_at_current_time(self):
        self.wrapper.initialize(0.0, 2.0)
        self.wrapper.reinitialize(1.0, 2.0, {"vehicle.s_start": 4.0}, {"Integer": 1}, recovering=True)
        self.fmu.terminate.assert_not_called()
        self.fmu.freeInstance.assert_called_once()
        self.assertEqual(self.fmu.setupExperiment.call_args, call(startTime=1.0, stopTime=2.0))
        self.fmu.setReal.assert_called_once_with([11], [4.0])
        self.fmu.setInteger.assert_called_once_with([2], [1])
        self.assertEqual(self.wrapper.time, 1.0)
        self.fmu.doStep.reset_mock()
        self.wrapper.step(.02)
        self.fmu.doStep.assert_called_once_with(currentCommunicationPoint=1.0, communicationStepSize=.02)

    def test_typed_io_and_step_timing(self):
        self.assertIsNone(self.wrapper.time)
        self.wrapper.initialize(2.0, 3.0)
        self.assertEqual(self.wrapper.time, 2.0)
        with self.assertRaises(AttributeError):
            self.wrapper.time = 5.0
        self.assertEqual(self.fmu.mock_calls, [
            call.instantiate(),
            call.setupExperiment(startTime=2.0, stopTime=3.0),
            call.enterInitializationMode(),
            call.exitInitializationMode(),
        ])
        self.wrapper.set_inputs({"Real": 0.5, "Integer": 2, "Enumeration": 3, "Boolean": True})
        self.fmu.setReal.assert_called_once_with([1], [0.5])
        self.fmu.setInteger.assert_called_once_with([2, 3], [2, 3])
        self.fmu.setBoolean.assert_called_once_with([4], [True])
        self.fmu.getReal.return_value = [4.5]
        self.fmu.getInteger.return_value = [3]
        self.fmu.getBoolean.return_value = [1]
        self.assertEqual(self.wrapper.get_output("speed"), 4.5)
        self.fmu.getReal.assert_called_once_with([6])
        self.assertEqual(self.wrapper.get_output("Integer"), 3)
        self.assertEqual(self.wrapper.get_output("Enumeration"), 3)
        self.assertEqual(self.fmu.getInteger.call_args_list, [call([2]), call([3])])
        self.assertIs(self.wrapper.get_output("Boolean"), True)
        self.fmu.getBoolean.assert_called_once_with([4])

        with patch("simulator.fmu_wrapper.perf_counter", side_effect=[1, 1.002, 2, 2.003]):
            self.assertAlmostEqual(self.wrapper.step(0.125), 2.0)
            self.assertAlmostEqual(self.wrapper.step(0.25), 3.0)
        self.assertEqual(self.fmu.doStep.call_args_list, [
            call(currentCommunicationPoint=2.0, communicationStepSize=0.125),
            call(currentCommunicationPoint=2.125, communicationStepSize=0.25),
        ])
        self.assertEqual(self.wrapper.time, 2.375)
        self.wrapper.close()
        self.assertIsNone(self.wrapper.time)

    def test_get_outputs_batches_mixed_types_and_preserves_request_order(self):
        names = ["speed", "Enumeration", "Boolean", "Real", "Integer"]
        self.wrapper.prepare_outputs(names)
        self.extract.assert_not_called()
        self.wrapper.initialize(0.0, 1.0)
        self.fmu.getReal.return_value = [4.5, 0.5]
        self.fmu.getInteger.return_value = [3, 2]
        self.fmu.getBoolean.return_value = [1]

        with patch.object(self.wrapper, "_variable_access") as lookup:
            outputs = self.wrapper.get_outputs(iter(names))
        lookup.assert_not_called()

        self.assertEqual(list(outputs), names)
        self.assertEqual(outputs, dict(zip(names, [4.5, 3, True, 0.5, 2], strict=True)))
        self.assertIs(outputs["Boolean"], True)
        self.fmu.getReal.assert_called_once_with([6, 1])
        self.fmu.getInteger.assert_called_once_with([3, 2])
        self.fmu.getBoolean.assert_called_once_with([4])

    def test_get_outputs_validates_batch_before_reading(self):
        self.wrapper.initialize(0.0, 1.0)
        self.assertEqual(self.wrapper.get_outputs([]), {})
        with self.assertRaisesRegex(ValueError, "variable not found"):
            self.wrapper.get_outputs(["speed", "missing"])
        with self.assertRaisesRegex(TypeError, "Unsupported FMI type"):
            self.wrapper.get_outputs(["speed", "String"])
        self.fmu.getReal.assert_not_called()
        self.fmu.getInteger.assert_not_called()
        self.fmu.getBoolean.assert_not_called()

    def test_invalid_variable_requests(self):
        self.wrapper.initialize(0.0, 1.0)
        with self.assertRaisesRegex(ValueError, "variable not found"):
            self.wrapper.get_output("missing")
        with self.assertRaisesRegex(TypeError, "Unsupported FMI type"):
            self.wrapper.get_output("String")
        with self.assertRaisesRegex(ValueError, "not an input"):
            self.wrapper.set_inputs({"Real": 0.5, "speed": 1.0})
        self.fmu.setReal.assert_not_called()

    def test_initialization_failure_frees_instance_and_removes_directory(self):
        self.fmu.setupExperiment.side_effect = RuntimeError("setup failed")
        with self.assertRaisesRegex(RuntimeError, "setup failed"):
            self.wrapper.initialize(0.0, 1.0)
        self.fmu.terminate.assert_not_called()
        self.fmu.freeInstance.assert_called_once()
        self.assertFalse(Path(self.extract.call_args.kwargs["unzipdir"]).exists())

    def test_extraction_failure_removes_directory(self):
        self.extract.side_effect = RuntimeError("extraction failed")
        with self.assertRaisesRegex(RuntimeError, "extraction failed"):
            self.wrapper.initialize(0.0, 1.0)
        self.fmu.instantiate.assert_not_called()
        self.assertFalse(Path(self.extract.call_args.kwargs["unzipdir"]).exists())

    def test_close_cleans_up_even_if_termination_fails(self):
        self.wrapper.initialize(0.0, 1.0)
        self.fmu.terminate.side_effect = RuntimeError("termination failed")
        with self.assertRaisesRegex(RuntimeError, "termination failed"):
            self.wrapper.close()
        self.wrapper.close()
        self.fmu.terminate.assert_called_once()
        self.fmu.freeInstance.assert_called_once()
        self.assertFalse(Path(self.extract.call_args.kwargs["unzipdir"]).exists())

    def test_optional_pose_is_written_after_setup_before_entering_initialization(self):
        from configuration import PlanarPose
        from simulator.vehicle_run import planar_initial_parameters

        pose = PlanarPose(100, 20, 0.5)
        wrapper = FMUWrapper("test.fmu", initial_parameters=planar_initial_parameters(pose))
        self.addCleanup(wrapper.close)
        wrapper.initialize(0.0, 1.0)
        self.assertEqual(self.fmu.mock_calls, [
            call.instantiate(), call.setupExperiment(startTime=0.0, stopTime=1.0),
            call.setReal([11, 12, 13], [100.0, 20.0, 0.5]),
            call.enterInitializationMode(), call.exitInitializationMode(),
        ])

    def test_invalid_initialization_fields_fail_without_partial_writes(self):
        for name, value, message in (
            ("missing", 1.0, "not found: missing"),
            ("Real", 1.0, "not a writable initialization parameter"),
            ("vehicle.w_start", True, "requires a valid Real"),
        ):
            with self.subTest(name=name):
                wrapper = FMUWrapper("test.fmu", initial_parameters={"vehicle.s_start": 1.0, name: value})
                with self.assertRaisesRegex(RuntimeError, message):
                    wrapper.initialize(0.0, 1.0)
                self.fmu.setReal.assert_not_called()
                self.fmu.enterInitializationMode.assert_not_called()
                self.fmu.freeInstance.assert_called()
