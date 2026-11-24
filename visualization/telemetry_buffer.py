from collections import deque
from enum import Enum
from math import isfinite

from communication.messages import TelemetrySample


class TelemetryStatus(Enum):
    WAITING = "Waiting for telemetry"
    RECEIVING = "Receiving telemetry"
    STALE = "No recent telemetry"


class TelemetryBuffer:
    def __init__(self, capacity: int = 2000, stale_after: float = 1.0):
        if capacity <= 0:
            raise ValueError("History size must be positive")
        if not isfinite(stale_after) or stale_after <= 0:
            raise ValueError("Telemetry stale threshold must be finite and positive")
        self._samples: deque[TelemetrySample] = deque(maxlen=capacity)
        self._stale_after = stale_after
        self._last_received_at: float | None = None

    def append(self, sample: TelemetrySample, received_at: float) -> None:
        self._samples.append(sample)
        self._last_received_at = received_at

    @property
    def latest(self) -> TelemetrySample | None:
        return self._samples[-1] if self._samples else None

    @property
    def samples(self) -> tuple[TelemetrySample, ...]:
        return tuple(self._samples)

    def status(self, now: float) -> TelemetryStatus:
        if self._last_received_at is None:
            return TelemetryStatus.WAITING
        if now - self._last_received_at >= self._stale_after:
            return TelemetryStatus.STALE
        return TelemetryStatus.RECEIVING
