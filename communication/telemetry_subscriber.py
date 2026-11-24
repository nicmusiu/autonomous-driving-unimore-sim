from __future__ import annotations

from typing import TYPE_CHECKING

import zmq

from .messages import TelemetrySample, decode_state, decode_telemetry

if TYPE_CHECKING:
    from simulator.simulation_engine import VehicleState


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
        payload = self._receive_payload(timeout_ms)
        return None if payload is None else decode_state(payload)

    def receive_sample(self, timeout_ms: int | None = None) -> TelemetrySample | None:
        """Receive the telemetry record without importing simulation modules."""
        payload = self._receive_payload(timeout_ms)
        return None if payload is None else decode_telemetry(payload)

    def _receive_payload(self, timeout_ms: int | None) -> bytes | None:
        if timeout_ms == 0:
            try:
                return self._socket.recv(flags=zmq.DONTWAIT)
            except zmq.Again:
                return None
        if timeout_ms is not None and not self._socket.poll(timeout_ms, zmq.POLLIN):
            return None
        return self._socket.recv()

    def close(self):
        if self._socket is not None:
            self._socket.close(linger=0)
            self._socket = None
        self._context.term()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
