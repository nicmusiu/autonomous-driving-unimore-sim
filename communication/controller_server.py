import zmq

from controllers import BaseController

from .messages import decode_state, encode_command, encode_error


class ControllerServer:
    """Serve one controller over a REP socket on the calling thread."""

    def __init__(self, controller: BaseController, endpoint: str):
        if not endpoint.startswith("tcp://"):
            raise ValueError("Expected a tcp:// controller endpoint")
        self._controller = controller
        self._socket = zmq.Context.instance().socket(zmq.REP)
        try:
            self._socket.bind(endpoint)
        except zmq.ZMQError as error:
            self.close()
            raise RuntimeError(f"Cannot bind controller server to {endpoint}: {error}") from error
        self.endpoint = self._socket.getsockopt_string(zmq.LAST_ENDPOINT)

    def serve_once(self):
        payload = self._socket.recv()
        try:
            state = decode_state(payload)
            command = self._controller.compute(state.sim_time, state)
            reply = encode_command(state.sim_time, command)
        except Exception as error:
            reply = encode_error(f"{type(error).__name__}: {error}")
        self._socket.send(reply)

    def serve_forever(self):
        while True:
            self.serve_once()

    def close(self):
        self._socket.close(linger=0)
