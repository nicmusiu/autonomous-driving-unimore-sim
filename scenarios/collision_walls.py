"""Static hard-boundary collision rectangles and their uniform-grid index."""

from dataclasses import dataclass
from itertools import pairwise
from math import atan2, floor, hypot, isfinite

from collision_engine import ContactProperties, RectangleBody, Vector, resolve_collision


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


@dataclass(frozen=True, slots=True)
class WallGeometry:
    """Static rectangles in circuit order and their drawable footprints."""

    walls: tuple[RectangleBody, ...]
    polygons: tuple[tuple[Vector, ...], ...]
    circuits: tuple[range, range]

    @classmethod
    def from_track(cls, track, collision):
        if track is None or (track.hard_left is None and track.hard_right is None):
            return None
        x_left, y_left = track.hard_left or ((), ())
        return cls.from_boundaries(
            *(track.hard_right or ((), ())), collision.wall_thickness, x_left=x_left, y_left=y_left,
        )

    @classmethod
    def from_boundaries(cls, x_right, y_right, thickness, *, x_left, y_left):
        if not isfinite(thickness) or thickness <= 0:
            raise ValueError("Wall thickness must be finite and positive")
        left = tuple(_boundary_walls(x_left, y_left, thickness, outward=1))
        right = tuple(_boundary_walls(x_right, y_right, thickness, outward=-1))
        walls = left + right
        return cls(walls, tuple(wall.corners() for wall in walls),
                   (range(len(left)), range(len(left), len(walls))))


class CollisionWalls:
    """Index static wall geometry and group adjacent loaded segments."""

    @classmethod
    def from_track(cls, track, collision):
        if not collision.enabled:
            return None
        geometry = WallGeometry.from_track(track, collision)
        if geometry is None:
            return None
        return cls(geometry=geometry, stiffness=collision.stiffness, damping=collision.damping,
                   friction_coefficient=collision.friction_coefficient,
                   friction_velocity_epsilon=collision.friction_velocity_epsilon)

    def __init__(self, x_right=(), y_right=(), thickness=0.5, *, x_left=(), y_left=(),
                 cell_size=5.0, stiffness=1e6, damping=1e4,
                 friction_coefficient=0.0, friction_velocity_epsilon=0.1,
                 geometry=None, properties=None):
        if not (isfinite(cell_size) and cell_size > 0):
            raise ValueError("Wall grid cell size must be finite and positive")
        self._properties = (properties if properties is not None else
                            ContactProperties(stiffness, damping, friction_coefficient, friction_velocity_epsilon))
        if geometry is None:
            geometry = WallGeometry.from_boundaries(x_right, y_right, thickness, x_left=x_left, y_left=y_left)
        self.walls = geometry.walls
        self.polygons = geometry.polygons
        self._circuits = geometry.circuits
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

    def _nearby_indices(self, vehicle):
        bounds = _bounds(vehicle.corners())
        x_min, y_min, x_max, y_max = bounds
        indices = {index for cell in self._cells(bounds) for index in self._grid.get(cell, ())}
        for index in sorted(indices):
            left, bottom, right, top = self._bounds[index]
            if left <= x_max and x_min <= right and bottom <= y_max and y_min <= top:
                yield index

    def nearby(self, vehicle: RectangleBody) -> tuple[RectangleBody, ...]:
        """Return walls whose cached AABBs overlap the vehicle AABB, in track order."""
        return tuple(self.walls[index] for index in self._nearby_indices(vehicle))

    def _contact_loads(self, vehicle):
        for index in self._nearby_indices(vehicle):
            loads = resolve_collision(vehicle, self.walls[index], properties=self._properties)
            if loads.contact is not None:
                yield index, loads

    def resolve(self, vehicle: RectangleBody):
        """Return pairwise loads for walls in contact with the vehicle."""
        return tuple(loads for _, loads in self._contact_loads(vehicle))

    def resolve_groups(self, vehicle: RectangleBody):
        """Group consecutive loaded segments on each boundary, including the seam."""
        active = [(index, loads) for index, loads in self._contact_loads(vehicle)
                  if loads.force_a != (0.0, 0.0)]
        if len(active) <= 1:
            return tuple((loads,) for _, loads in active)
        groups = []
        for circuit in self._circuits:
            runs = []
            previous = None
            first = None
            for index, loads in active:
                if index not in circuit:
                    continue
                if previous is None or index != previous + 1:
                    runs.append([])
                runs[-1].append(loads)
                if first is None:
                    first = index
                previous = index
            if len(runs) > 1 and first == circuit.start and previous == circuit.stop - 1:
                runs[0].extend(runs.pop())
            groups.extend(runs)
        return groups
