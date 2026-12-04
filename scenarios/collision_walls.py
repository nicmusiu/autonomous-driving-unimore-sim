"""Static hard-boundary collision rectangles and their uniform-grid index."""

from itertools import pairwise
from math import atan2, floor, hypot, isfinite

from collision_engine import RectangleBody, resolve_collision


def _bounds(corners):
    xs, ys = zip(*corners)
    return min(xs), min(ys), max(xs), max(ys)


def _join_extension(incoming, outgoing, thickness, outward):
    cross = -outward * (incoming[0] * outgoing[1] - incoming[1] * outgoing[0])
    if cross <= 0:
        # The rectangles already overlap on this side of the turn.
        return 0.0
    dot = incoming[0] * outgoing[0] + incoming[1] * outgoing[1]
    # Project the intersection of the exterior offset lines onto either segment.
    # The half-angle identity on the second branch is stable near sharp turns.
    return thickness * (cross / (1 + dot) if dot >= 0 else (1 - dot) / cross)


def _boundary_walls(x_coords, y_coords, thickness, outward):
    # Discard consecutive duplicates and normalize closing points rounded by the export.
    points = []
    for x, y in zip(x_coords, y_coords, strict=True):
        point = (float(x), float(y))
        if not points or point != points[-1]:
            points.append(point)
    if not points:
        return
    if hypot(points[-1][0] - points[0][0], points[-1][1] - points[0][1]) <= 1e-9:
        points.pop()
    if len(set(points)) < 3:
        raise ValueError("A collision wall circuit requires at least three distinct boundary points")
    points.append(points[0])

    directions, lengths = [], []
    for (x1, y1), (x2, y2) in pairwise(points):
        dx, dy = x2 - x1, y2 - y1
        length = hypot(dx, dy)
        directions.append((dx / length, dy / length))
        lengths.append(length)
    extensions = [_join_extension(directions[i - 1], direction, thickness, outward)
                  for i, direction in enumerate(directions)]

    offset = outward * thickness / 2
    for i, ((x, y), (dx, dy), length) in enumerate(zip(points, directions, lengths)):
        before, after = extensions[i], extensions[(i + 1) % len(extensions)]
        center = (length + after - before) / 2
        yield RectangleBody(
            (x + center * dx - offset * dy, y + center * dy + offset * dx),
            length + before + after, thickness, yaw=atan2(dy, dx),
        )


class CollisionWalls:
    """Build and index one static RectangleBody per nonzero boundary segment."""

    @classmethod
    def from_track(cls, track, collision):
        if not collision.enabled or track is None or (track.hard_left is None and track.hard_right is None):
            return None
        x_left, y_left = track.hard_left or ((), ())
        return cls(
            *(track.hard_right or ((), ())), collision.wall_thickness, x_left=x_left, y_left=y_left,
            stiffness=collision.stiffness, damping=collision.damping,
            friction_coefficient=collision.friction_coefficient,
            friction_velocity_epsilon=collision.friction_velocity_epsilon,
        )

    def __init__(self, x_right=(), y_right=(), thickness=0.5, *, x_left=(), y_left=(),
                 cell_size=5.0, stiffness=1e6, damping=1e4,
                 friction_coefficient=0.0, friction_velocity_epsilon=0.1):
        if not (isfinite(thickness) and isfinite(cell_size) and thickness > 0 and cell_size > 0):
            raise ValueError("Wall thickness and grid cell size must be finite and positive")
        if not (isfinite(stiffness) and isfinite(damping) and stiffness >= 0 and damping >= 0):
            raise ValueError("Contact stiffness and damping must be finite and nonnegative")
        self._stiffness, self._damping = stiffness, damping
        if not isfinite(friction_coefficient) or friction_coefficient < 0:
            raise ValueError("Contact friction coefficient must be finite and nonnegative")
        if not isfinite(friction_velocity_epsilon) or friction_velocity_epsilon <= 0:
            raise ValueError("Contact friction velocity epsilon must be finite and positive")
        self._friction_coefficient = friction_coefficient
        self._friction_velocity_epsilon = friction_velocity_epsilon
        self.walls = (
            *_boundary_walls(x_left, y_left, thickness, outward=1),
            *_boundary_walls(x_right, y_right, thickness, outward=-1),
        )
        self.polygons = tuple(wall.corners() for wall in self.walls)
        self._bounds = tuple(map(_bounds, self.polygons))
        self._cell_size = cell_size
        self._grid = {}
        for index, bounds in enumerate(self._bounds):
            for cell in self._cells(bounds):
                self._grid.setdefault(cell, []).append(index)

    def _cells(self, bounds):
        x_min, y_min, x_max, y_max = (floor(value / self._cell_size) for value in bounds)
        for x in range(x_min, x_max + 1):
            for y in range(y_min, y_max + 1):
                yield x, y

    def nearby(self, vehicle: RectangleBody) -> tuple[RectangleBody, ...]:
        """Return walls whose cached AABBs overlap the vehicle AABB, in track order."""
        bounds = _bounds(vehicle.corners())
        x_min, y_min, x_max, y_max = bounds
        indices = {index for cell in self._cells(bounds) for index in self._grid.get(cell, ())}
        candidates = []
        for index in sorted(indices):
            left, bottom, right, top = self._bounds[index]
            if left <= x_max and x_min <= right and bottom <= y_max and y_min <= top:
                candidates.append(self.walls[index])
        return tuple(candidates)

    def resolve(self, vehicle: RectangleBody):
        """Return pairwise loads for walls in contact with the vehicle."""
        return tuple(loads for wall in self.nearby(vehicle)
                     if (loads := resolve_collision(
                         vehicle, wall, stiffness=self._stiffness, damping=self._damping,
                         friction_coefficient=self._friction_coefficient,
                         friction_velocity_epsilon=self._friction_velocity_epsilon,
                     )).contact is not None)
