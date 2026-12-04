import json
from pathlib import Path

import numpy as np

from .track import TrackData


_GEOMETRY = {
    "X": "x", "Y": "y", "Xl": "x_left", "Yl": "y_left", "Xr": "x_right", "Yr": "y_right",
}


def _read_track(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("track must be a JSON object")
    return data


def _profiles(data):
    profiles = data.get("speed_profiles", {})
    if not isinstance(profiles, dict):
        raise ValueError("speed_profiles must be a JSON object")
    return profiles


def _array(value, name, minimum=1):
    if not isinstance(value, list) or any(isinstance(item, list) for item in value):
        raise ValueError(f"{name} must be a one-dimensional array")
    if len(value) < minimum:
        raise ValueError(f"{name} must contain at least {minimum} point(s)")
    if any(type(item) not in (int, float) for item in value):
        raise ValueError(f"{name} must contain only numbers")
    array = np.asarray(value, dtype=np.float64)
    if not np.isfinite(array).all():
        raise ValueError(f"{name} must contain only finite numbers")
    return array


def _match(array, expected, name):
    if len(array) != expected:
        raise ValueError(f"{name} has {len(array)} points, expected {expected}")


def _hard_boundary(data, side):
    x_name, y_name = f"X{side}_hard", f"Y{side}_hard"
    x = _array(data.get(x_name, []), x_name, minimum=0)
    y = _array(data.get(y_name, []), y_name, minimum=0)
    if not len(x) and not len(y):
        return None
    if x_name not in data or y_name not in data:
        missing = x_name if x_name not in data else y_name
        raise ValueError(f"{x_name}/{y_name} is incomplete: missing {missing}")
    _match(y, len(x), y_name)
    if len(set(zip(x, y, strict=True))) < 3:
        raise ValueError(f"{x_name}/{y_name} must contain at least three distinct points")
    x.flags.writeable = y.flags.writeable = False
    return x, y


def _yaw_in_radians(yaw, x, y, unit):
    if unit == "rad":
        return yaw
    if unit == "deg":
        return np.deg2rad(yaw)
    if not np.any(yaw):
        return yaw

    # Only infer radians with strong directional evidence. Ambiguous or non-tangent
    # headings require an explicit unit so the loader never silently converts them.
    dx, dy = np.diff(x), np.diff(y)
    moving = (dx != 0) | (dy != 0)
    if np.any(moving):
        direction = np.arctan2(dy[moving], dx[moving])
        errors = []
        for headings in (yaw, np.deg2rad(yaw)):
            difference = headings[:-1][moving] - direction
            errors.append(np.quantile(np.abs(np.arctan2(np.sin(difference), np.cos(difference))), 0.95))
        if errors[0] <= 0.1 and errors[1] > 0.2:
            return yaw
    raise ValueError("Yaw units are ambiguous or not confirmed as radians; specify yaw_unit='rad' or 'deg'")


def load_track(path, speed_profile=None, *, yaw_unit=None, speed_unit=None):
    """Load supported fields, preserving coordinates and sample order.

    Geometry and distances use metres. Explicit yaw units are 'rad' or 'deg'.
    A selected speed profile requires 'm/s' or 'km/h' as its explicit unit.
    """
    try:
        if yaw_unit not in (None, "rad", "deg"):
            raise ValueError("yaw_unit must be 'rad' or 'deg'")
        if speed_unit not in (None, "m/s", "km/h"):
            raise ValueError("speed_unit must be 'm/s' or 'km/h'")
        data = _read_track(path)
        geometry = {}
        for source, target in _GEOMETRY.items():
            if source not in data:
                raise ValueError(f"Missing required field {source}")
            geometry[target] = _array(data[source], source, minimum=2 if source in ("X", "Y") else 1)
        n = len(geometry["x"])
        _match(geometry["y"], n, "Y")
        _match(geometry["y_left"], len(geometry["x_left"]), "Yl")
        _match(geometry["y_right"], len(geometry["x_right"]), "Yr")

        name = data.get("name")
        if "name" in data and not isinstance(name, str):
            raise ValueError("name must be a string")
        yaw = s = ds = v_ref = None
        if "Yaw" in data:
            yaw = _array(data["Yaw"], "Yaw")
            _match(yaw, n, "Yaw")
            yaw = _yaw_in_radians(yaw, geometry["x"], geometry["y"], yaw_unit)
        if "S" in data:
            s = _array(data["S"], "S")
            _match(s, n, "S")
            if np.any(s[1:] < s[:-1]):
                raise ValueError("S must be nondecreasing")
        if "ds" in data:
            ds = data["ds"]
            if type(ds) not in (int, float) or not np.isfinite(float(ds)) or ds <= 0:
                raise ValueError("ds must be a positive finite number")
            ds = float(ds)

        if speed_profile is not None:
            profiles = _profiles(data)
            if not isinstance(speed_profile, str) or speed_profile not in profiles:
                raise ValueError(f"Unknown speed profile {speed_profile!r}")
            profile = profiles[speed_profile]
            label = f"speed_profiles.{speed_profile}.vx"
            if not isinstance(profile, dict) or "vx" not in profile:
                raise ValueError(f"Missing {label} array")
            v_ref = _array(profile["vx"], label)
            _match(v_ref, n, label)
            if np.any(v_ref < 0):
                raise ValueError(f"{label} must be nonnegative")
            if speed_unit is None:
                raise ValueError(f"{label} units are unspecified; supply speed_unit='m/s' or 'km/h'")
            if speed_unit == "km/h":
                v_ref = v_ref / 3.6

        for array in (*geometry.values(), yaw, s, v_ref):
            if array is not None:
                array.flags.writeable = False
        return TrackData(**geometry, name=name, yaw=yaw, s=s, ds=ds, v_ref=v_ref,
                         hard_left=_hard_boundary(data, "l"), hard_right=_hard_boundary(data, "r"))
    except (OSError, ValueError, OverflowError) as error:
        raise ValueError(f"Invalid track {path}: {error}") from error
