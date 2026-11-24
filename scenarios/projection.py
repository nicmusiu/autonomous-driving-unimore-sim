from dataclasses import dataclass
from math import isfinite, pi, tau

import numpy as np

from .track import TrackData


@dataclass(frozen=True)
class TrackingError:
    s: float
    lateral_error: float
    heading_error: float


class TrackProjection:
    """Precompute reference segments for repeated nearest-segment queries."""

    def __init__(self, track: TrackData):
        points = np.column_stack((track.x, track.y))
        starts = points[:-1]
        deltas = np.diff(points, axis=0)
        lengths = np.hypot(deltas[:, 0], deltas[:, 1])
        valid = lengths > 0
        if not valid.any():
            raise ValueError("Track projection requires a nonzero-length reference segment")
        self._starts = starts[valid]
        self._lengths = lengths[valid]
        self._tangents = deltas[valid] / self._lengths[:, None]
        self._headings = np.arctan2(self._tangents[:, 1], self._tangents[:, 0])
        self._s = np.concatenate(([0.0], np.cumsum(self._lengths)))
        self._closed = np.array_equal(points[0], points[-1])

    def __call__(self, x: float, y: float, yaw: float) -> TrackingError:
        if not all(isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Track projection requires finite X, Y and yaw")
        relative = (x, y) - self._starts
        along = np.clip(np.einsum("ij,ij->i", relative, self._tangents), 0, self._lengths)
        offsets = relative - along[:, None] * self._tangents
        index = np.argmin(np.einsum("ij,ij->i", offsets, offsets))
        s = self._s[index] + along[index]
        if self._closed:
            s %= self._s[-1]
        dx, dy = offsets[index]
        tx, ty = self._tangents[index]
        return TrackingError(float(s), float(ty * -dx + tx * dy),
                             float((yaw - self._headings[index] + pi) % tau - pi))


def project_to_track(track: TrackData, x: float, y: float, yaw: float) -> TrackingError:
    """Project a single pose. Reuse TrackProjection for repeated queries."""
    return TrackProjection(track)(x, y, yaw)
