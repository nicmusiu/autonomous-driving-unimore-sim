"""Pairwise 2D contact detection and loads in global SI coordinates."""

from dataclasses import dataclass
from math import cos, isfinite, sin, tanh


__all__ = ["Vector", "Moment", "RectangleBody", "ContactProperties", "Contact", "CollisionLoads",
           "detect_contact", "resolve_collision"]

type Vector = tuple[float, float]
type Moment = tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class ContactProperties:
    """SI contact coefficients and world-Z contact heights relative to each CoM."""

    stiffness: float = 1e6
    damping: float = 1e4
    friction_coefficient: float = 0.0
    friction_velocity_epsilon: float = 0.1
    height_a: float = 0.0
    height_b: float = 0.0

    def __post_init__(self):
        if not (isfinite(self.stiffness) and isfinite(self.damping)
                and self.stiffness >= 0 and self.damping >= 0):
            raise ValueError("Contact stiffness and damping must be finite and nonnegative")
        if not isfinite(self.friction_coefficient) or self.friction_coefficient < 0:
            raise ValueError("Contact friction coefficient must be finite and nonnegative")
        if not isfinite(self.friction_velocity_epsilon) or self.friction_velocity_epsilon <= 0:
            raise ValueError("Contact friction velocity epsilon must be finite and positive")
        if not (isfinite(self.height_a) and isfinite(self.height_b)):
            raise ValueError("Contact heights must be finite")


_DEFAULT_PROPERTIES = ContactProperties()


@dataclass(frozen=True, slots=True)
class RectangleBody:
    """Pose and velocity at the CoM, with a body-local CoM-to-box-center offset."""

    center_of_mass: Vector
    length: float
    width: float
    yaw: float = 0.0
    center_offset: Vector = (0.0, 0.0)
    velocity: Vector = (0.0, 0.0)
    yaw_rate: float = 0.0

    def __post_init__(self):
        if not (isfinite(self.length) and isfinite(self.width) and self.length > 0 and self.width > 0):
            raise ValueError("Rectangle length and width must be finite and positive")
        if not all(map(isfinite, (*self.center_of_mass, *self.center_offset, *self.velocity,
                                  self.yaw, self.yaw_rate))):
            raise ValueError("Rectangle position, offset, orientation and velocities must be finite")

    def corners(self) -> tuple[Vector, ...]:
        """Return the four global vertices in counterclockwise order."""
        c, s = cos(self.yaw), sin(self.yaw)
        dx, dy = self.center_offset
        x = self.center_of_mass[0] + c * dx - s * dy
        y = self.center_of_mass[1] + s * dx + c * dy
        return tuple((x + u, y + v) for u, v in _corners(
            (c, s), (-s, c), self.length / 2, self.width / 2,
        ))


@dataclass(frozen=True, slots=True)
class Contact:
    """World XY contact point and unit normal from A to B, with penetration in metres."""

    normal: Vector
    penetration: float
    point: Vector


@dataclass(frozen=True, slots=True)
class CollisionLoads:
    """Global XY forces and CCW moments about each CoM."""

    force_a: Vector = (0.0, 0.0)
    force_b: Vector = (0.0, 0.0)
    moment_a: float = 0.0
    moment_b: float = 0.0
    contact: Contact | None = None
    height_a: float = 0.0
    height_b: float = 0.0

    @property
    def moment_a_xyz(self) -> Moment:
        fx, fy = self.force_a
        return -self.height_a * fy, self.height_a * fx, self.moment_a

    @property
    def moment_b_xyz(self) -> Moment:
        fx, fy = self.force_b
        return -self.height_b * fy, self.height_b * fx, self.moment_b


_NO_LOADS = CollisionLoads()


def _dot(a: Vector, b: Vector) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(a: Vector, b: Vector) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _corners(longitudinal: Vector, lateral: Vector, half_length: float, half_width: float):
    lx, ly = longitudinal[0] * half_length, longitudinal[1] * half_length
    wx, wy = lateral[0] * half_width, lateral[1] * half_width
    return [(lx + wx, ly + wy), (-lx + wx, -ly + wy),
            (-lx - wx, -ly - wy), (lx - wx, ly - wy)]


def _clip(vertices: list[Vector], axis: Vector, limit: float) -> list[Vector]:
    """Keep the polygon on the dot(point, axis) <= limit side of a line."""
    clipped = []
    previous = vertices[-1]
    previous_distance = limit - _dot(previous, axis)
    for current in vertices:
        distance = limit - _dot(current, axis)
        if (previous_distance >= 0) != (distance >= 0):
            fraction = previous_distance / (previous_distance - distance)
            clipped.append((previous[0] + fraction * (current[0] - previous[0]),
                            previous[1] + fraction * (current[1] - previous[1])))
        if distance >= 0:
            clipped.append(current)
        previous, previous_distance = current, distance
    return clipped


def _centroid(vertices: list[Vector]) -> Vector | None:
    # Triangulate about the first vertex to avoid cancellation for thin intersections.
    x0, y0 = vertices[0]
    area_twice = moment_x = moment_y = 0.0
    previous = (vertices[1][0] - x0, vertices[1][1] - y0)
    for x, y in vertices[2:]:
        current = (x - x0, y - y0)
        weight = _cross(previous, current)
        area_twice += weight
        moment_x += weight * (previous[0] + current[0])
        moment_y += weight * (previous[1] + current[1])
        previous = current
    if area_twice == 0:
        return None
    return x0 + moment_x / (3 * area_twice), y0 + moment_y / (3 * area_twice)


def detect_contact(a: RectangleBody, b: RectangleBody) -> Contact | None:
    """Return positive-area contact with a normal pointing from A toward B."""
    ax, ay = cos(a.yaw), sin(a.yaw)
    bx, by = cos(b.yaw), sin(b.yaw)
    a_forward, a_left = (ax, ay), (-ay, ax)
    b_forward, b_left = (bx, by), (-by, bx)
    al, aw, bl, bw = a.length / 2, a.width / 2, b.length / 2, b.width / 2
    af, at = a.center_offset
    bf, bt = b.center_offset
    offset_a = (ax * af - ay * at, ay * af + ax * at)
    offset_b = (bx * bf - by * bt, by * bf + bx * bt)
    delta = (b.center_of_mass[0] - a.center_of_mass[0] + (offset_b[0] - offset_a[0]),
             b.center_of_mass[1] - a.center_of_mass[1] + (offset_b[1] - offset_a[1]))
    penetration = float("inf")
    normal = a_forward
    for axis in (a_forward, a_left, b_forward, b_left):
        radius_a = al * abs(_dot(a_forward, axis)) + aw * abs(_dot(a_left, axis))
        radius_b = bl * abs(_dot(b_forward, axis)) + bw * abs(_dot(b_left, axis))
        separation = _dot(delta, axis)
        # Distance to separate along this axis, including when one interval contains the other.
        depth = radius_a + radius_b - abs(separation)
        if depth <= 0:
            return None
        if depth < penetration:
            penetration = depth
            normal = axis if separation >= 0 else (-axis[0], -axis[1])

    # Clip A against B's four half-planes, using global axes translated to A's box center.
    vertices = _corners(a_forward, a_left, al, aw)
    for axis, extent in ((b_forward, bl), (b_left, bw)):
        projection = _dot(delta, axis)
        vertices = _clip(vertices, axis, extent + projection)
        if len(vertices) < 3:
            return None
        vertices = _clip(vertices, (-axis[0], -axis[1]), extent - projection)
        if len(vertices) < 3:
            return None
    centroid = _centroid(vertices)
    if centroid is None:
        return None
    point = (a.center_of_mass[0] + (offset_a[0] + centroid[0]),
             a.center_of_mass[1] + (offset_a[1] + centroid[1]))
    return Contact(normal, penetration, point)


def resolve_collision(a: RectangleBody, b: RectangleBody, *,
                      properties: ContactProperties | None = None,
                      stiffness: float = 1e6, damping: float = 1e4,
                      friction_coefficient: float = 0.0, friction_velocity_epsilon: float = 0.1) -> CollisionLoads:
    """Return world-frame pair loads about each CoM. Legacy coefficient keywords remain supported."""
    if properties is None:
        coefficients = (stiffness, damping, friction_coefficient, friction_velocity_epsilon)
        properties = (_DEFAULT_PROPERTIES if coefficients == (1e6, 1e4, 0.0, 0.1)
                      else ContactProperties(*coefficients))
    elif (stiffness, damping, friction_coefficient, friction_velocity_epsilon) != (1e6, 1e4, 0.0, 0.1):
        raise TypeError("Pass contact properties or legacy coefficients, not both")
    contact = detect_contact(a, b)
    if contact is None:
        return _NO_LOADS

    x, y = contact.point
    r_a = (x - a.center_of_mass[0], y - a.center_of_mass[1])
    r_b = (x - b.center_of_mass[0], y - b.center_of_mass[1])
    v_a = (a.velocity[0] - a.yaw_rate * r_a[1], a.velocity[1] + a.yaw_rate * r_a[0])
    v_b = (b.velocity[0] - b.yaw_rate * r_b[1], b.velocity[1] + b.yaw_rate * r_b[0])
    relative_velocity = (v_b[0] - v_a[0], v_b[1] - v_a[1])
    normal_speed = _dot(relative_velocity, contact.normal)
    normal_force = max(0.0, properties.stiffness * contact.penetration - properties.damping * normal_speed)
    nx, ny = contact.normal
    force_b = (normal_force * nx, normal_force * ny)
    if normal_force and properties.friction_coefficient:
        tangent = (-ny, nx)
        tangential_speed = _dot(relative_velocity, tangent)
        friction = -properties.friction_coefficient * normal_force * tanh(
            tangential_speed / properties.friction_velocity_epsilon)
        force_b = (force_b[0] + friction * tangent[0], force_b[1] + friction * tangent[1])
    force_a = (-force_b[0], -force_b[1])
    return CollisionLoads(force_a, force_b, _cross(r_a, force_a), _cross(r_b, force_b), contact,
                          properties.height_a, properties.height_b)
