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

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        if self._socket is None:
            raise ControllerCommunicationError("Remote controller connection is closed")
        if not isinstance(vehicle_state, VehicleState) or sim_time != vehicle_state.sim_time:
            raise ValueError("RemoteController requires a VehicleState with the requested simulation time")
        payload = encode_state(vehicle_state)
        operation = "connecting and sending a request to"
        try:
            self._socket.send(payload)
            operation = "waiting for a response from"
            reply = self._socket.recv()
            operation = "decoding the reply from"
            reply_time, command = decode_command(reply)
            if reply_time != sim_time:
                raise ValueError(f"Expected simulation time {sim_time}, received {reply_time}")
            return command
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
