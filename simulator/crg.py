"""OpenCRG evaluation and static chassis pose fit. No FMI or rendering dependencies."""

import ctypes as ct
import os
from threading import Lock

import numpy as np

POSE_KEYS = ("s", "w", "yaw", "height", "pitch", "roll")


def scalar(key, path):
    for line in path.read_text(encoding="latin1").splitlines():
        if line.partition("=")[0].strip() == key:
            fields = line.partition("=")[2].split()
            if fields:
                return float(fields[0])
    raise ValueError(f"Missing {key} in {path}")


class Road:
    """The ASAM bridge releases all its datasets together. Own it exclusively."""

    _owner = Lock()

    def __init__(self, path, lib):
        self.lib = ct.CDLL(str(lib.resolve()))
        ptr = np.ctypeslib.ndpointer(np.float64, flags="C_CONTIGUOUS")
        try:
            self.lib.road_open.argtypes = [ct.c_char_p, ptr]
        except AttributeError as error:
            raise ValueError(
                f"{lib} must be the compiled OpenCRG grid bridge"
            ) from error
        self.lib.project.argtypes = [ct.c_int, ct.c_int, ptr]
        self.lib.grid.argtypes = [ct.c_int] * 3 + [ptr] * 3
        self.lib.project.restype = self.lib.grid.restype = (
            self.lib.crgMemRelease.restype
        ) = None
        self.m = np.full(9, np.nan)
        if not self._owner.acquire(blocking=False):
            raise RuntimeError("An OpenCRG road is already open in this process")
        self._closed = False
        try:
            self.cp = self.lib.road_open(os.fsencode(path), self.m)
            a, b, c, d, du, dv = self.m[:6]
            if (
                self.cp < 0
                or not np.isfinite(self.m[:6]).all()
                or a >= b
                or c >= d
                or du <= 0
                or dv <= 0
            ):
                raise ValueError(f"Cannot load regular CRG grid {path}")
        except BaseException:
            self.close()
            raise

    def close(self):
        if not self._closed:
            self._closed = True
            try:
                self.lib.crgMemRelease()
            finally:
                self._owner.release()

    def at(self, xy):
        """Project an N by 2 world XY array to native u, v and absolute Z."""
        if self._closed:
            raise RuntimeError("OpenCRG road is closed")
        if not np.isfinite(xy).all():
            raise ValueError("Nonfinite road coordinates")
        p = np.full((len(xy), 6), np.nan)
        p[:, :2] = xy
        self.lib.project(self.cp, len(p), p)
        a, b, c, d = self.m[:4]
        if not np.isfinite(p).all() or np.any(
            (p[:, 2] < a)
            | (p[:, 2] > b)
            | (p[:, 3] < c)
            | (p[:, 3] > d)
            | (p[:, 5] > 1e-5)
        ):
            raise ValueError("Chassis or tire contact is outside the valid CRG surface")
        return p[:, 2:5]

    def frame(self, x, y):
        """Return u, v, Z, heading, longitudinal and lateral slopes, and unit normal."""
        u, v, z = self.at([[x, y]])[0]
        a, b, c, d, du, dv = self.m[:6]
        us = np.clip([u - du, u, u + du], a, b)
        vs = np.clip([v - dv, v, v + dv], c, d)
        p = np.empty((3, 3, 3))
        self.lib.grid(self.cp, 3, 3, us, vs, p)
        f = p[2, 1] - p[0, 1]
        l = p[1, 2] - p[1, 0]
        heading = np.arctan2(f[1], f[0])
        grade, bank = [r[2] / np.linalg.norm(r[:2]) for r in (f, l)]
        n = np.cross(f, l)
        n /= np.linalg.norm(n)
        if not np.isfinite(n).all() or n[2] <= 0:
            raise ValueError("Invalid local road frame")
        return u, v, z, heading, grade, bank, n


class Initializer:
    """One calibrated road for the lifetime of a simulator run."""

    def __init__(self, config, calibration, resources):
        if calibration is None:
            raise ValueError("model.crg requires crg_calibration in model.yaml")
        if resources.tire_directory is None:
            raise ValueError("CRG initialization requires external_resources.tire_directory")
        embedded = calibration.fmu_road
        if resources.working_directory is not None:
            embedded = resources.working_directory / embedded
        if not config.road_file.samefile(embedded):
            raise ValueError(
                "model.crg.road_file differs from the FMU road in this working directory"
            )
        self.config = config
        self.calibration = calibration
        self.radius, self.stiffness = tire_data(resources.tire_directory)

    def __enter__(self):
        self.road = Road(self.config.road_file, self.config.library)
        return self

    def __exit__(self, *exc):
        self.road.close()

    def __call__(self, pose):
        if pose is None:
            raise ValueError("CRG initialization requires a global pose")
        return calculate(
            self.road,
            (pose.x, pose.y, pose.yaw),
            self.calibration,
            self.radius,
            self.stiffness,
        )


def tire_data(tir):
    files = [tir / (s + ".tir") for s in ("FL", "FR", "RL", "RR")]
    radius, stiffness = [
        np.array([scalar(key, f) for f in files])
        for key in ("UNLOADED_RADIUS", "VERTICAL_STIFFNESS")
    ]
    if (
        not np.isfinite([radius, stiffness]).all()
        or np.any(radius <= 0)
        or np.any(stiffness <= 0)
    ):
        raise ValueError("Invalid tire radius or stiffness")
    return radius, stiffness


def calculate(road, goal, calibration, radius, stiffness):
    x, y, yaw = goal
    if not np.isfinite(goal).all():
        raise ValueError("Nonfinite CRG start")
    u, v, z, heading, grade, _, n = road.frame(x, y)
    front, back = calibration.front_hub, calibration.rear_hub
    hubs = np.repeat(np.array([front, back], dtype=float), 2, axis=0)
    hubs[1::2, 1] *= -1
    mass = calibration.mass
    rear = (front[0] - calibration.com_x) / (front[0] - back[0])
    load = mass * 9.81 * n[2] * np.repeat([1 - rear, rear], 2) / 2
    loaded = radius - load / stiffness
    forward = np.array([np.cos(yaw), np.sin(yaw), 0])
    forward[2] = -forward @ n / n[2]
    forward /= np.linalg.norm(forward)
    left = np.cross(n, forward)
    origin = np.array([x, y, z])
    # Small-angle rigid-body fit. Include the measured camber-related lateral
    # displacement of the contact relative to each hub in the radius projection.
    lateral = np.repeat(
        [calibration.front_contact_offset, calibration.rear_contact_offset], 2
    )
    lateral[1::2] *= -1
    if np.any(loaded <= abs(lateral)):
        raise ValueError("Loaded tire radius incompatible with contact offsets")
    xy = (
        origin[:2]
        + hubs[:, 0, None] * forward[:2]
        + (hubs[:, 1] + lateral)[:, None] * left[:2]
    )
    ground = road.at(xy)[:, 2]
    delta = (np.column_stack((xy, ground)) - origin) @ n
    design = np.column_stack((np.ones(4), -hubs[:, 0], hubs[:, 1]))
    h, pitch, roll = np.linalg.lstsq(
        design, delta + np.sqrt(loaded**2 - lateral**2) - hubs[:, 2], rcond=None
    )[0]
    # A warped footprint can leave a wheel above the road even if every
    # query is in bounds. Check contact against each free tire radius.
    clearance = hubs[:, 2] + design @ [h, pitch, roll] - delta
    if np.any(clearance <= 0) or np.any(np.hypot(clearance, lateral) >= radius):
        raise ValueError("CRG chassis fit cannot support all four tires")
    # R_road @ Rz(relative) @ Ry(pitch) @ Rx(roll). Solve for the
    # desired horizontal bearing of the pitched forward axis.
    tangent = np.array([np.cos(heading), np.sin(heading), grade])
    tangent /= np.linalg.norm(tangent)
    transverse = np.cross(n, tangent)
    side = np.array([-np.sin(yaw), np.cos(yaw), 0])
    a, b = side @ tangent, side @ transverse
    relative = np.arcsin(np.tan(pitch) * (side @ n) / np.hypot(a, b)) - np.arctan2(a, b)
    relative = np.arctan2(np.sin(relative), np.cos(relative))
    values = (u, v, relative, h, pitch, roll)
    if not np.isfinite(values).all():
        raise ValueError("Invalid CRG chassis orientation")
    return {
        calibration.parameters[key]: float(value)
        for key, value in zip(POSE_KEYS, values, strict=True)
    }
