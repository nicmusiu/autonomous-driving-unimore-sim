import zmq

from simulator.simulation_engine import VehicleState

from .messages import decode_state


class TelemetrySubscriber:
    """Connect a SUB socket and decode timestamped vehicle states."""

    def __init__(self, endpoint: str, *, high_water_mark: int = 100):
        if not endpoint.startswith("tcp://"):
            raise ValueError("Expected a tcp:// telemetry endpoint")
        if high_water_mark <= 0:
            raise ValueError("Telemetry high-water mark must be positive")
        self._context = zmq.Context()
        self._socket = None
        try:
            self._socket = self._context.socket(zmq.SUB)
            self._socket.setsockopt(zmq.RCVHWM, high_water_mark)
            self._socket.setsockopt(zmq.SUBSCRIBE, b"")
            self._socket.connect(endpoint)
        except BaseException:
            self.close()
            raise

    def receive(self, timeout_ms: int | None = None) -> VehicleState | None:
        """Receive one state, returning None if the optional poll times out."""
        if timeout_ms is not None and not self._socket.poll(timeout_ms, zmq.POLLIN):
            return None
        return decode_state(self._socket.recv())

    def close(self):
        if self._socket is not None:
            self._socket.close(linger=0)
            self._socket = None
        self._context.term()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
