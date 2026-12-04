"""Simulation-time kinematics on a smooth interpolation of the track reference."""

from bisect import bisect_right
from math import atan2, hypot

import numpy as np

from collision_engine import RectangleBody


class OpponentTrajectory:
    def __init__(self, track, box):
        points = np.column_stack((track.x, track.y))
        points = points[np.r_[True, np.any(np.diff(points, axis=0) != 0, axis=1)]]
        if len(points) < 2:
            raise ValueError("Opponents require a nonzero-length reference trajectory")
        self.closed = np.array_equal(points[0], points[-1])
        delta = np.diff(points, axis=0)
        lengths = np.hypot(*delta.T)
        directions = delta / lengths[:, None]
        tangent = np.vstack((directions[0], directions[:-1] + directions[1:], directions[-1]))
        curvature = np.zeros_like(points)
        curvature[1:-1] = 2 * np.diff(directions, axis=0) / (lengths[:-1] + lengths[1:])[:, None]
        if self.closed:
            tangent[0] = tangent[-1] = directions[-1] + directions[0]
            curvature[0] = curvature[-1] = 2 * (directions[0] - directions[-1]) / (lengths[0] + lengths[-1])
        # A reversal has no unique vertex tangent. Use the outgoing direction there.
        norms = np.hypot(*tangent.T)
        degenerate = norms < 1e-12
        outgoing = np.vstack((directions, directions[0] if self.closed else directions[-1]))
        tangent[degenerate] = outgoing[degenerate]
        norms[degenerate] = 1.0
        tangent /= norms[:, None]

        # Quintic Hermite segments share position, tangent, and second derivative
        # at every knot, including the seam of a closed reference.
        scale = lengths[:, None]
        linear = tangent[:-1] * scale
        quadratic = curvature[:-1] * scale**2 / 2
        position_residual = delta - linear - quadratic
        tangent_residual = tangent[1:] * scale - linear - 2 * quadratic
        curvature_residual = curvature[1:] * scale**2 - 2 * quadratic
        cubic = 10 * position_residual - 4 * tangent_residual + curvature_residual / 2
        quartic = -15 * position_residual + 7 * tangent_residual - curvature_residual
        quintic = 6 * position_residual - 3 * tangent_residual + curvature_residual / 2
        coefficients = np.column_stack((lengths, points[:-1], linear, quadratic, cubic, quartic, quintic))
        self._segments = tuple(map(tuple, coefficients.tolist()))
        self._distances = (0.0, *np.cumsum(lengths).tolist())
        self.length = self._distances[-1]
        self._box = box

    def body(self, opponent, elapsed):
        s = opponent.initial_s + opponent.speed * elapsed
        speed = opponent.speed
        if self.closed:
            s %= self.length
        elif s >= self.length:
            s, speed = self.length, 0.0
        elif s < 0:
            s, speed = 0.0, 0.0
        i = min(bisect_right(self._distances, s) - 1, len(self._segments) - 1)
        length, x, y, mx, my, ax, ay, bx, by, cx, cy, dx5, dy5 = self._segments[i]
        t = (s - self._distances[i]) / length
        x += ((((dx5 * t + cx) * t + bx) * t + ax) * t + mx) * t
        y += ((((dy5 * t + cy) * t + by) * t + ay) * t + my) * t
        dx = (((5 * dx5 * t + 4 * cx) * t + 3 * bx) * t + 2 * ax) * t + mx
        dy = (((5 * dy5 * t + 4 * cy) * t + 3 * by) * t + 2 * ay) * t + my
        norm = hypot(dx, dy)
        if norm <= 1e-12 * length:
            # At a stationary point of the interpolant use the chord direction.
            dx, dy, norm, speed = mx + ax + bx + cx + dx5, my + ay + by + cy + dy5, length, 0.0
        ux, uy = dx / norm, dy / norm
        ddx = ((20 * dx5 * t + 12 * cx) * t + 6 * bx) * t + 2 * ax
        ddy = ((20 * dy5 * t + 12 * cy) * t + 6 * by) * t + 2 * ay
        yaw_rate = (ux * ddy - uy * ddx) / norm * (speed / length)
        offset = opponent.lateral_offset
        velocity = norm * (speed / length) - offset * yaw_rate
        box = self._box
        return RectangleBody(
            (x - uy * offset, y + ux * offset), box.length, box.width,
            yaw=atan2(uy, ux), center_offset=(box.offset_x, box.offset_y),
            velocity=(ux * velocity, uy * velocity), yaw_rate=yaw_rate,
        )
