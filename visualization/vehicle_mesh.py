"""Load and register vehicle meshes in the vehicle's CoM frame."""

import logging
from array import array
from dataclasses import dataclass
from pathlib import Path

import numpy as np


BODY_GROUPS = ("F1 Car Body.STEP", "F1 Car Body.STEP001")
FRONT_WHEELS = ("Wheel.STEP", "Wheel3.STEP")
REAR_WHEELS = ("Wheel4.STEP", "Wheel2.STEP")
# The OBJ's -Z side becomes vehicle left. Use telemetry order (FL, FR, RL, RR).
WHEEL_GROUPS = (FRONT_WHEELS[1], FRONT_WHEELS[0], REAR_WHEELS[1], REAR_WHEELS[0])


def _load_legacy_mesh(path, wheelbase, front_axle_x, axle_center_y, ground_z):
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


@dataclass
class MeshPart:
    faces: np.ndarray
    color: tuple | None = None
    normals: np.ndarray | None = None
    texture: Path | None = None
    uv: np.ndarray | None = None


def steering_wheel_frame(vertices, groups):
    """Fit the cabin rim in registered chassis coordinates, excluding the recessed hub."""
    faces = [part.faces for (name, _), part in groups.items() if name == "Steering_Wheel"]
    if not faces:
        return None
    points = vertices[np.unique(np.concatenate(faces))]
    # Sample the outer edge as viewed by the driver along the chassis X axis.
    angles = np.arange(64) * (2 * np.pi / 64)
    directions = np.stack((np.zeros_like(angles), np.cos(angles), np.sin(angles))).astype(np.float32)
    # Refine the silhouette once in the tilted rim plane so the thickness
    # of the grip does not bias the axis toward the chassis X axis.
    for _ in range(2):
        rim = points[(points @ directions).argmax(axis=0)]
        axis = np.linalg.eigh(np.cov(rim.T))[1][:, 0].astype(np.float32)
        directions -= np.outer(axis, axis @ directions)
    center = (rim.min(axis=0) + rim.max(axis=0)) / 2
    # Point toward the driver for positive counterclockwise steering.
    return center, -axis if axis[0] > 0 else axis


def _materials(path):
    properties = {}
    for line in path.read_text().splitlines():
        key, _, value = line.strip().partition(" ")
        if key == "newmtl":
            current = properties[value] = {}
        elif key in ("Kd", "d", "map_Kd"):
            current[key] = value.strip()

    missing = set()
    materials = {}
    for name, props in properties.items():
        texture = None
        if "map_Kd" in props:
            filename = Path(props["map_Kd"])
            # Blender may embed an absolute path from the artist's workstation.
            texture = path.parent / (filename.name if filename.is_absolute() else filename)
            if not texture.is_file():
                texture = path.parent / filename.name
            if not texture.is_file():
                missing.add(filename.name)
                texture = None
        # Blender exports linear diffuse values. The viewport uses display RGB.
        fallback = {"TYRE": .015, "vray_CARBONO": .025, "vray_SF_Disc": .15}.get(name, .55)
        rgb = np.array(props["Kd"].split(), float) if "Kd" in props else np.full(3, fallback)
        rgb = np.clip(rgb, 0, 1)
        rgb = np.where(rgb <= .0031308, 12.92 * rgb, 1.055 * rgb ** (1 / 2.4) - .055)
        materials[name] = ((*rgb, float(props.get("d", 1))), texture)
    if missing:
        logging.getLogger(__name__).warning("Missing diffuse textures: %s", ", ".join(sorted(missing)))
    return materials


def _read_export(path):
    positions, normals, uv = array("f"), array("f"), array("f")
    materials, batches = {}, {}
    obj = material = None
    with path.open("rb") as stream:
        for line in stream:
            key, _, value = line.partition(b" ")
            if key == b"mtllib":
                materials.update(_materials(path.parent / value.strip().decode()))
            elif key == b"o":
                obj = value.strip().decode()
            elif key == b"usemtl":
                material = value.strip().decode()
                indices = batches.setdefault((obj, material), array("I"))
            elif key == b"v":
                positions.extend(map(float, value.split()))
            elif key == b"vn":
                normals.extend(map(float, value.split()))
            elif key == b"vt":
                uv.extend(map(float, value.split()))
            elif key == b"f":
                # These five 80 m planes are the export studio, outside the car.
                if obj in ("Plane", "Plane.001", "Plane.002", "Plane.003", "Plane.004"):
                    continue
                if material is None:
                    raise ValueError("missing usemtl")
                refs = value.replace(b"//", b"/0/").replace(b"/", b" ").split()
                if len(refs) == 9:
                    indices.extend(map(int, refs))
                elif len(refs) == 12:
                    indices.extend(map(int, refs[:9] + refs[:3] + refs[6:]))
                else:
                    raise ValueError("expected triangles or quads with vertex normals")
    # OBJ +Z forward, +X left, +Y up. Cyclic permutation preserves winding.
    def chassis(data):
        return np.ascontiguousarray(np.frombuffer(data, np.float32).reshape(-1, 3)[:, [2, 0, 1]])

    return chassis(positions), chassis(normals), np.frombuffer(uv, np.float32).reshape(-1, 2), materials, batches


def _load_export(path, wheelbase, front_axle_x, axle_center_y, ground_z):
    vertices, normals, uv, materials, batches = _read_export(path)
    rims = dict(zip(("TIRE_LF", "TIRE_RF", "TIRE_LR", "TIRE_RR"), WHEEL_GROUPS))
    # The sedan exports both tires and rims as combined objects.
    sedan = ("Tire", "Tire") in batches
    combined = {"Tire", "Wheel"} if sedan else {"Object001"}
    parts = {}
    for (obj, name), data in batches.items():
        if not data:
            continue
        color, texture = materials[name]
        refs = np.frombuffer(data, np.uint32).reshape(-1, 3, 3) - 1
        if obj in combined:
            # Use the renderer's tire key for axle registration and wheel pivots.
            if sedan and obj == "Tire" and name == "Tire":
                name = "TYRE"
            centers = vertices[refs[:, :, 0]].mean(axis=1)
            quadrant = 2 * (centers[:, 0] < 0) + (centers[:, 1] < 0)
            pieces = ((wheel, refs[quadrant == i]) for i, wheel in enumerate(WHEEL_GROUPS))
        else:
            pieces = [(rims.get(obj, obj), refs)]
        for group, chunk in pieces:
            coords = uv[chunk[:, :, 1]] if texture else None
            parts[group, name] = MeshPart(chunk[:, :, 0].copy(), color,
                                          normals[chunk[:, :, 2]], texture, coords)

    tires = [vertices[parts[w, "TYRE"].faces.reshape(-1)] for w in WHEEL_GROUPS]
    centers = np.array([(t.min(0) + t.max(0)) / 2 for t in tires])
    front, rear = centers[:2, 0].mean(), centers[2:, 0].mean()
    if not front > rear or not np.isfinite(vertices).all():
        raise ValueError("invalid axle geometry")
    vertices -= (front, centers[:, 1].mean(), min(t[:, 2].min() for t in tires))
    vertices *= wheelbase / (front - rear)
    vertices += (front_axle_x, axle_center_y, ground_z)
    return vertices, parts


def load_vehicle_mesh(path, wheelbase, front_axle_x, axle_center_y, ground_z):
    args = path, wheelbase, front_axle_x, axle_center_y, ground_z
    try:
        with path.open("rb") as stream:
            for line in stream:
                if line.startswith((b"mtllib ", b"o ")):
                    return _load_export(*args)
                if line.startswith(b"g "):
                    break
    except (OSError, ValueError, OverflowError, KeyError, IndexError) as error:
        raise ValueError(f"Could not load vehicle mesh {path}: {error}") from error
    vertices, groups = _load_legacy_mesh(*args)
    return vertices, {(name, None): MeshPart(faces) for name, faces in groups.items()}
