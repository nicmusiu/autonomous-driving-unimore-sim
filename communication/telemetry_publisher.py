import zmq

from simulator.simulation_engine import VehicleState

from .messages import encode_state


class TelemetryPublisher:
    """Bind a best-effort PUB socket on the simulator thread."""

    def __init__(self, endpoint: str, *, high_water_mark: int = 100):
        if not endpoint.startswith("tcp://"):
            raise ValueError("Expected a tcp:// telemetry endpoint")
        if high_water_mark <= 0:
            raise ValueError("Telemetry high-water mark must be positive")
        self._context = zmq.Context()
        self._socket = None
        try:
            self._socket = self._context.socket(zmq.PUB)
            self._socket.setsockopt(zmq.SNDHWM, high_water_mark)
            self._socket.bind(endpoint)
            self.endpoint = self._socket.getsockopt_string(zmq.LAST_ENDPOINT)
        except BaseException:
            self.close()
            raise

    def publish(self, state: VehicleState, *, additional_signals=None) -> None:
        """Send a state without waiting for subscribers or queue space."""
        try:
            self._socket.send(encode_state(state, additional_signals=additional_signals), flags=zmq.DONTWAIT)
        except zmq.Again:
            pass

    def close(self):
        if self._socket is not None:
            self._socket.close(linger=0)
            self._socket = None
        self._context.term()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
