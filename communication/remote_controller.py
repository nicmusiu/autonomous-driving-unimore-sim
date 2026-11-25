from math import ceil
from time import monotonic, sleep

import zmq

from controllers import BaseController, VehicleCommand
from simulator.simulation_engine import VehicleState

from .messages import decode_command, encode_state


class ControllerCommunicationError(RuntimeError):
    """The remote controller could not provide a command."""


class RemoteController(BaseController):
    """Reuse one REQ socket until closed or a request fails."""

    def __init__(self, endpoint: str, *, connection_timeout_ms: int = 2000, response_timeout_ms: int = 2000):
        if any(type(timeout) is not int or not 0 < timeout <= 2**31 - 1
               for timeout in (connection_timeout_ms, response_timeout_ms)):
            raise ValueError("Connection and response timeouts must be positive integer milliseconds")
        if not endpoint.startswith("tcp://"):
            raise ValueError("Expected a tcp:// controller endpoint")
        self._endpoint = endpoint
        self._socket = zmq.Context.instance().socket(zmq.REQ)
        try:
            self._socket.setsockopt(zmq.LINGER, 0)
            # With IMMEDIATE, send waits for a connected peer before accepting a request.
            self._socket.setsockopt(zmq.IMMEDIATE, 1)
            self._socket.setsockopt(zmq.SNDTIMEO, connection_timeout_ms)
            self._socket.setsockopt(zmq.RCVTIMEO, response_timeout_ms)
            self._socket.connect(endpoint)
        except zmq.ZMQError as error:
            self.close()
            raise ControllerCommunicationError(f"Cannot connect to {endpoint}: {error}") from error

    def _encode_request(self, sim_time, vehicle_state):
        if self._socket is None:
            raise ControllerCommunicationError("Remote controller connection is closed")
        if not isinstance(vehicle_state, VehicleState) or sim_time != vehicle_state.sim_time:
            raise ValueError("RemoteController requires a VehicleState with the requested simulation time")
        return encode_state(vehicle_state)

    def wait_for_initial_command(self, state: VehicleState, timeout: float, publish_initial=None) -> VehicleCommand:
        """Wait on one outstanding request at a time until the startup deadline."""
        payload = self._encode_request(state.sim_time, state)
        deadline = monotonic() + timeout
        pending = False
        last_error = None
        ready_at = 0.0
        next_publication = 0.0
        try:
            while (now := monotonic()) < deadline:
                if publish_initial is not None and now >= next_publication:
                    publish_initial()
                    next_publication = now + 0.1
                remaining = deadline - monotonic()
                if remaining <= 0:
                    break
                delay = ready_at - monotonic()
                if delay > 0:
                    sleep(min(delay, remaining))
                    continue
                interval = ceil(min(0.1, remaining) * 1000)
                event = zmq.POLLIN if pending else zmq.POLLOUT
                if not (self._socket.poll(interval, event) & event) or monotonic() >= deadline:
                    continue
                try:
                    if not pending:
                        self._socket.send(payload, flags=zmq.DONTWAIT)
                        pending = True
                        continue
                    reply = self._socket.recv(flags=zmq.DONTWAIT)
                except zmq.Again:
                    continue
                pending = False
                try:
                    command = self._decode_reply(state.sim_time, reply)
                except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as error:
                    last_error = error
                    ready_at = monotonic() + 0.1
                else:
                    if monotonic() < deadline:
                        return command
            detail = f" (last invalid reply: {last_error})" if last_error is not None else ""
            raise ControllerCommunicationError(
                f"Timed out waiting for the first controller command from {self._endpoint}{detail}"
            )
        except zmq.ZMQError as error:
            self.close()
            raise ControllerCommunicationError(f"Failed during controller startup at {self._endpoint}: {error}") from error
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _decode_reply(sim_time, reply):
        reply_time, command = decode_command(reply)
        if reply_time != sim_time:
            raise ValueError(f"Expected simulation time {sim_time}, received {reply_time}")
        return command

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        payload = self._encode_request(sim_time, vehicle_state)
        operation = "connecting and sending a request to"
        try:
            self._socket.send(payload)
            operation = "waiting for a response from"
            reply = self._socket.recv()
            operation = "decoding the reply from"
            return self._decode_reply(sim_time, reply)
        except zmq.Again as error:
            self.close()
            raise ControllerCommunicationError(f"Timed out {operation} {self._endpoint}") from error
        except (zmq.ZMQError, ValueError, KeyError, TypeError, AttributeError, OverflowError) as error:
            self.close()
            raise ControllerCommunicationError(f"Failed while {operation} {self._endpoint}: {error}") from error

    def close(self):
        if self._socket is not None:
            self._socket.close(linger=0)
            self._socket = None
