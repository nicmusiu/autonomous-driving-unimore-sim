from dataclasses import replace
from queue import Queue
from socket import AF_INET, SOCK_STREAM, socket
from threading import Event, Thread
from time import monotonic
from unittest import TestCase
from unittest.mock import Mock

from communication.controller_server import ControllerServer
from communication.messages import decode_command, decode_state, decode_telemetry, encode_command, encode_state
from communication.remote_controller import ControllerCommunicationError, RemoteController
from communication.telemetry_publisher import TelemetryPublisher
from communication.telemetry_subscriber import TelemetrySubscriber
from controllers import BaseController, VehicleCommand
from simulator import FMUWrapper
from simulator.simulation_engine import SimulationEngine, VehicleState


def vehicle_state(sim_time):
    return VehicleState(sim_time, 1.5, 20.0, 2, (1.0, 2.0, 3.0, 4.0))


class MessageTests(TestCase):
    def test_state_and_command_round_trip(self):
        state = vehicle_state(0.02)
        self.assertEqual(decode_state(encode_state(state)), state)
        for gear in (None, 2):
            with self.subTest(gear=gear):
                command = VehicleCommand(1.0, 0.0, -0.25, gear)
                payload = encode_command(state.sim_time, command)
                self.assertEqual(b'"gear"' in payload, gear is not None)
                self.assertEqual(decode_command(payload), (0.02, command))
                sample = replace(state, applied_command=command)
                self.assertEqual(decode_state(encode_state(sample)), sample)

    def test_extended_state_round_trip_preserves_com_telemetry(self):
        state = replace(
            vehicle_state(0.02), position_x=10, position_y=20, yaw=0.3, lateral_velocity=-0.2,
            yaw_rate=0.1, chassis_x=11, chassis_y=21, rear_axle_x=9, rear_axle_y=19,
            applied_command=VehicleCommand(0.5, 0, 0.2),
        )
        payload = encode_state(state)
        self.assertEqual(decode_state(payload), state)
        sample = decode_telemetry(payload)
        self.assertEqual((sample.position_x, sample.position_y), (state.com_x, state.com_y))
        self.assertEqual((sample.rear_axle_x, sample.rear_axle_y), (9, 19))
        self.assertEqual((sample.chassis_x, sample.chassis_y), (11, 21))
        self.assertEqual((sample.longitudinal_velocity, sample.lateral_velocity), (state.vx, state.vy))
        self.assertEqual(sample.applied_command.steering, 0.2)
        self.assertIsNone(decode_state(encode_state(vehicle_state(0))).rear_axle_x)

    def test_rejects_invalid_command_and_state(self):
        with self.assertRaisesRegex(ValueError, "throttle"):
            decode_command(b'{"sim_time": 0, "command": {"throttle": 2, "brake": 0, "steering": 0}}')
        with self.assertRaisesRegex(ValueError, "four wheel"):
            decode_state(
                b'{"sim_time": 0, "longitudinal_velocity": 0, "engine_speed": 0, '
                b'"current_gear": 1, "wheel_angular_velocities": [0, 0]}'
            )


class CommunicationTests(TestCase):
    def start_server(self, controller, request_count):
        ready = Queue()
        failures = []
        finished = Event()

        def serve():
            try:
                server = ControllerServer(controller, "tcp://127.0.0.1:*")
            except Exception as error:
                ready.put(error)
                return
            try:
                ready.put(server.endpoint)
                for _ in range(request_count):
                    server.serve_once()
                # Keep the socket open until the client has consumed the final reply.
                finished.wait()
            except Exception as error:
                failures.append(error)
            finally:
                server.close()

        thread = Thread(target=serve, daemon=True)
        thread.start()
        endpoint = ready.get(timeout=3)
        if isinstance(endpoint, Exception):
            raise endpoint
        self.addCleanup(self.finish_server, thread, failures, finished)
        return endpoint

    def finish_server(self, thread, failures, finished):
        finished.set()
        thread.join(timeout=3)
        self.assertFalse(thread.is_alive(), "Test controller server did not finish")
        self.assertEqual(failures, [])

    def make_engine(self, controller, *, additional_signals=None, **kwargs):
        fmu = Mock(spec=FMUWrapper)
        fmu.step.return_value = 0.25
        fmu.get_outputs.side_effect = lambda names: dict.fromkeys(names, fmu.step.call_count)
        engine = SimulationEngine(
            fmu,
            controller,
            dt_fmu=0.001,
            dt_controller=0.020,
            state_variables={
                "longitudinal_velocity": "velocity",
                "engine_speed": "engine",
                "current_gear": "gear",
                "wheel_angular_velocities": ("w1", "w2", "w3", "w4"),
                **(additional_signals or {}),
            },
            **kwargs,
        )
        return engine, fmu

    def test_engine_sends_current_state_at_each_controller_update(self):
        hosted = Mock(spec=BaseController)
        hosted.compute.side_effect = lambda time, state: VehicleCommand(0.5, 0.0, time)
        client = RemoteController(self.start_server(hosted, 3))
        self.addCleanup(client.close)
        engine, fmu = self.make_engine(client)

        engine.run(0.0, 0.041)

        self.assertEqual(hosted.compute.call_count, 3)
        self.assertEqual([call.args[0] for call in hosted.compute.call_args_list], [0.0, 0.02, 0.04])
        for index, call in enumerate(hosted.compute.call_args_list):
            time, state = call.args
            self.assertEqual(state.sim_time, time)
            self.assertEqual(state.longitudinal_velocity, index * 20)
        self.assertEqual(
            [call.args[0]["steering"] for call in fmu.set_inputs.call_args_list],
            [0.0] * 20 + [0.02] * 20 + [0.04],
        )

    def test_local_and_remote_controllers_receive_identical_extended_states(self):
        local = Mock(spec=BaseController)
        hosted = Mock(spec=BaseController)
        local.compute.return_value = hosted.compute.return_value = VehicleCommand(0.5, 0, 0)
        remote = RemoteController(self.start_server(hosted, 2))
        self.addCleanup(remote.close)
        mapping = {
            "chassis_x": "cx", "chassis_y": "cy", "position_x": "mx", "position_y": "my",
            "rear_wheel_centers": (("lx", "ly"), ("rx", "ry")), "lateral_velocity": "vy",
            "yaw_matrix": ("t11", "t12"), "yaw_rate": "yaw_rate",
        }
        fixed = {"cx": 13, "cy": 14, "mx": 12, "my": 14, "lx": 10, "ly": 15, "rx": 12, "ry": 13,
                 "t11": 1, "t12": 0, "vy": 0.1, "yaw_rate": 0.2}
        for controller in (local, remote):
            engine, fmu = self.make_engine(controller, additional_signals=mapping)
            fmu.get_outputs.side_effect = lambda names: {
                name: fixed.get(name, fmu.step.call_count) for name in names
            }
            engine.run(0, 0.04)
        self.assertEqual(hosted.compute.call_args_list, local.compute.call_args_list)
        state = hosted.compute.call_args.args[1]
        self.assertEqual((state.chassis_x, state.chassis_y), (13, 14))
        self.assertEqual((state.com_x, state.com_y), (12, 14))
        self.assertEqual((state.rear_axle_x, state.rear_axle_y), (11, 14))
        self.assertEqual((state.vx, state.vy, state.yaw, state.yaw_rate), (20, 0.1, 0, 0.2))

    def test_missing_server_stops_engine_and_closes_fmu(self):
        # Reserve the address without listening so no ZeroMQ peer can connect.
        reservation = self.enterContext(socket(AF_INET, SOCK_STREAM))
        reservation.bind(("127.0.0.1", 0))
        endpoint = f"tcp://127.0.0.1:{reservation.getsockname()[1]}"
        client = RemoteController(endpoint, connection_timeout_ms=100)
        self.addCleanup(client.close)
        engine, fmu = self.make_engine(client)

        started = monotonic()
        with self.assertRaisesRegex(ControllerCommunicationError, "Timed out connecting"):
            engine.run(0.0, 0.020)
        self.assertLess(monotonic() - started, 3.0)
        fmu.step.assert_not_called()
        fmu.close.assert_called_once_with()

    def test_response_timeout_never_reuses_the_last_command(self):
        release = Event()
        hosted = Mock(spec=BaseController)

        def compute(time, state):
            if time > 0:
                release.wait(timeout=3)
            return VehicleCommand(1.0, 0.0, 0.0)

        hosted.compute.side_effect = compute
        client = RemoteController(self.start_server(hosted, 2), response_timeout_ms=200)
        self.addCleanup(client.close)
        self.addCleanup(release.set)
        self.assertEqual(client.compute(0.0, vehicle_state(0.0)), VehicleCommand(1.0, 0.0, 0.0))
        with self.assertRaisesRegex(ControllerCommunicationError, "waiting for a response"):
            client.compute(0.02, vehicle_state(0.02))
        with self.assertRaisesRegex(ControllerCommunicationError, "connection is closed"):
            client.compute(0.04, vehicle_state(0.04))

    def test_startup_retries_invalid_reply_and_uses_first_valid_command_at_time_zero(self):
        hosted = Mock(spec=BaseController)
        first = VehicleCommand(0.5, 0.0, 0.25)
        next_command = VehicleCommand(0.0, 0.5, -0.25)
        hosted.compute.side_effect = [ValueError("not ready"), first, next_command]
        client = RemoteController(self.start_server(hosted, 3))
        self.addCleanup(client.close)
        samples = Mock()
        startup_telemetry = Mock()
        engine, fmu = self.make_engine(
            client, sample_callback=samples, dt_sample=0.020,
            startup_command=lambda state, publish: client.wait_for_initial_command(state, 2, publish),
            startup_telemetry=startup_telemetry,
        )
        startup_telemetry.side_effect = lambda *_: fmu.step.assert_not_called()

        engine.run(0.0, 0.021)

        self.assertEqual([call.args[0] for call in hosted.compute.call_args_list], [0, 0, 0.020])
        self.assertEqual([call.args[0].applied_command for call in samples.call_args_list],
                         [first, next_command])
        self.assertTrue(startup_telemetry.called)
        for call in startup_telemetry.call_args_list:
            self.assertEqual(call.args[0].sim_time, 0)
            self.assertEqual(call.args[0].applied_command, VehicleCommand(0, 0, 0))
        self.assertEqual([call.args[0]["steering"] for call in fmu.set_inputs.call_args_list],
                         [0] + [first.steering] * 20 + [next_command.steering])

    def test_startup_timeout_closes_socket_and_fmu_without_sampling_or_stepping(self):
        reservation = self.enterContext(socket(AF_INET, SOCK_STREAM))
        reservation.bind(("127.0.0.1", 0))
        endpoint = f"tcp://127.0.0.1:{reservation.getsockname()[1]}"
        client = RemoteController(endpoint)
        self.addCleanup(client.close)
        samples = Mock()
        engine, fmu = self.make_engine(
            client, sample_callback=samples, dt_sample=0.020,
            startup_command=lambda state, publish: client.wait_for_initial_command(state, 0.15, publish),
        )
        started = monotonic()
        with self.assertRaisesRegex(ControllerCommunicationError, "first controller command"):
            engine.run(0.0, 0.020)
        self.assertGreaterEqual(monotonic() - started, 0.15)
        fmu.step.assert_not_called()
        fmu.close.assert_called_once_with()
        samples.assert_not_called()
        with self.assertRaisesRegex(ControllerCommunicationError, "connection is closed"):
            client.compute(0.0, vehicle_state(0.0))

    def test_server_error_is_reported_to_client(self):
        hosted = Mock(spec=BaseController)
        hosted.compute.side_effect = RuntimeError("controller failed")
        client = RemoteController(self.start_server(hosted, 1))
        self.addCleanup(client.close)
        with self.assertRaisesRegex(ControllerCommunicationError, "controller failed"):
            client.compute(0.0, vehicle_state(0.0))

    def test_simulation_with_telemetry_and_no_subscribers(self):
        controller = Mock(spec=BaseController)
        controller.compute.return_value = VehicleCommand(1.0, 0.0, 0.0)
        with TelemetryPublisher("tcp://127.0.0.1:*", high_water_mark=1) as publisher:
            engine, fmu = self.make_engine(
                controller,
                sample_callback=lambda state, outputs, tat: publisher.publish(state),
                dt_sample=0.001,
            )
            engine.run(0.0, 0.100)
            self.assertEqual(fmu.step.call_count, 100)
            fmu.close.assert_called_once_with()

    def test_telemetry_round_trip_over_tcp(self):
        sample = vehicle_state(0.123)
        with TelemetryPublisher("tcp://127.0.0.1:*") as publisher:
            with TelemetrySubscriber(publisher.endpoint) as subscriber:
                self.assertIsNone(subscriber.receive(timeout_ms=0))
                deadline = monotonic() + 3.0
                received = None
                # Subscribers can miss publications while their TCP subscription is established.
                while received is None and monotonic() < deadline:
                    publisher.publish(sample)
                    received = subscriber.receive(timeout_ms=50)
                self.assertEqual(received, sample)
