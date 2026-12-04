"""Load and register the original F1 mesh in the vehicle's CoM frame."""

from array import array
from pathlib import Path

import numpy as np


DEFAULT_MESH = Path(__file__).resolve().parents[1] / "assets/vehicles/F1_Car.obj"
BODY_GROUPS = ("F1 Car Body.STEP", "F1 Car Body.STEP001")
FRONT_WHEELS = ("Wheel.STEP", "Wheel3.STEP")
REAR_WHEELS = ("Wheel4.STEP", "Wheel2.STEP")
# The OBJ's -Z side becomes vehicle left. Use telemetry order (FL, FR, RL, RR).
WHEEL_GROUPS = (FRONT_WHEELS[1], FRONT_WHEELS[0], REAR_WHEELS[1], REAR_WHEELS[0])


def load_vehicle_mesh(path, wheelbase, front_axle_x, axle_center_y, ground_z):
    """Return CoM-relative vertices and the original triangles grouped by OBJ name."""
    coordinates = array("f")
    groups = {}
    faces = None
    try:
        with path.open("rb") as stream:
            for line in stream:
                if line.startswith(b"v "):
                    x, y, z = line.split()[1:]
                    coordinates.extend((float(x), float(y), float(z)))
                elif line.startswith(b"g "):
                    name = line[2:].strip().decode()
                    if name in groups:
                        raise ValueError(f"duplicate group {name!r}")
                    faces = groups[name] = array("I")
                elif line.startswith(b"f "):
                    if faces is None:
                        raise ValueError("face outside a named group")
                    a, b, c = line.split()[1:]
                    faces.extend(int(ref.split(b"/", 1)[0]) - 1 for ref in (a, b, c))

        expected = (*BODY_GROUPS, *FRONT_WHEELS, *REAR_WHEELS)
        if groups.keys() != set(expected) or not all(groups.values()):
            raise ValueError("expected two body groups and four wheel groups")
        vertices = np.frombuffer(coordinates, dtype=np.float32).reshape(-1, 3)
        triangles = {name: np.frombuffer(indices, dtype=np.uint32).reshape(-1, 3)
                     for name, indices in groups.items()}
        if not np.isfinite(vertices).all() or any(face.max() >= len(vertices) for face in triangles.values()):
            raise ValueError("invalid vertices or face indices")

        wheel_bounds = {}
        for name in (*FRONT_WHEELS, *REAR_WHEELS):
            points = vertices[triangles[name]]
            wheel_bounds[name] = (points.min(axis=(0, 1)), points.max(axis=(0, 1)))
        front = np.mean([np.mean(wheel_bounds[name], axis=0) for name in FRONT_WHEELS], axis=0)
        rear = np.mean([np.mean(wheel_bounds[name], axis=0) for name in REAR_WHEELS], axis=0)
        source_wheelbase = float(front[0] - rear[0])
        if source_wheelbase <= 0:
            raise ValueError("expected front wheels on the positive X side of the rear wheels")
        contact_y = min(bounds[0][1] for bounds in wheel_bounds.values())

        # OBJ +X is forward, -Z is left and +Y is up. Keep the original winding.
        origin = np.array([front[0], contact_y, (front[2] + rear[2]) / 2], dtype=np.float64)
        local = (vertices - origin)[:, (0, 2, 1)]
        local[:, 1] *= -1
        local *= wheelbase / source_wheelbase
        local += (front_axle_x, axle_center_y, ground_z)
        return np.ascontiguousarray(local, dtype=np.float32), triangles
    except (OSError, ValueError, OverflowError) as error:
        raise ValueError(f"Could not load vehicle mesh {path}: {error}") from error
