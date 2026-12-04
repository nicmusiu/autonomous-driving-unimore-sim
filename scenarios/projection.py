from dataclasses import dataclass
from math import isfinite, pi, tau

import numpy as np

from configuration import PlanarPose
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
        self._yaw = None if track.yaw is None else (track.yaw[:-1][valid], track.yaw[1:][valid])

    def _nearest(self, x, y, indices=slice(None)):
        tangents = self._tangents[indices]
        relative = (x, y) - self._starts[indices]
        along = np.clip(np.einsum("ij,ij->i", relative, tangents), 0, self._lengths[indices])
        offsets = relative - along[:, None] * tangents
        nearest = np.argmin(np.einsum("ij,ij->i", offsets, offsets))
        index = nearest if isinstance(indices, slice) else indices[nearest]
        return index, along[nearest], offsets[nearest]

    def reset_pose(self, x, y, s_hint=None, *, fallback_s=None):
        """Project the CoM onto the reference, searching near a valid station first."""
        if not all(isfinite(value) for value in (x, y)):
            raise ValueError("Reset requires a finite ego CoM position")
        indices = slice(None)
        length = self._s[-1]
        if s_hint is None or not isfinite(s_hint) or not 0 <= s_hint <= length:
            s_hint = fallback_s
        if s_hint is not None and isfinite(s_hint) and 0 <= s_hint <= length:
            delta = self._s[:-1] + self._lengths / 2 - s_hint
            if self._closed:
                delta = (delta + length / 2) % length - length / 2
            # Include segments intersecting the 30 m window on either side of the hint.
            indices = np.flatnonzero(np.abs(delta) <= 30 + self._lengths / 2)
        index, along, _ = self._nearest(x, y, indices)
        px, py = self._starts[index] + along * self._tangents[index]
        yaw = self._headings[index]
        if self._yaw is not None:
            start, end = (headings[index] for headings in self._yaw)
            yaw = start + along / self._lengths[index] * ((end - start + pi) % tau - pi)
        return PlanarPose(float(px), float(py), float((yaw + pi) % tau - pi))

    def __call__(self, x: float, y: float, yaw: float) -> TrackingError:
        if not all(isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Track projection requires finite X, Y and yaw")
        index, along, (dx, dy) = self._nearest(x, y)
        s = self._s[index] + along
        if self._closed:
            s %= self._s[-1]
        tx, ty = self._tangents[index]
        return TrackingError(float(s), float(ty * -dx + tx * dy),
                             float((yaw - self._headings[index] + pi) % tau - pi))


def project_to_track(track: TrackData, x: float, y: float, yaw: float) -> TrackingError:
    """Project a single pose. Reuse TrackProjection for repeated queries."""
    return TrackProjection(track)(x, y, yaw)
