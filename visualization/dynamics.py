from math import cos, degrees, isfinite, sin, tau

import numpy as np


_OUTLINE = np.array([
    (2.3, 0.0), (1.5, 0.9), (-2.1, 0.9), (-2.1, -0.9), (1.5, -0.9), (2.3, 0.0),
])


def vehicle_outline(x, y, yaw):
    """Return a forward-pointing outline rotated CCW in global XY coordinates."""
    c, s = cos(yaw), sin(yaw)
    return _OUTLINE @ np.array([[c, s], [-s, c]]) + (x, y)


def valid(*values):
    return all(value is not None and isfinite(value) for value in values)


def acceleration_g(value):
    return value / 9.80665


def engine_rpm(value):
    return value * (60 / tau)


def speed_kmh(value):
    return value * 3.6


def pedal_percent(value):
    return value * 100.0


def steering_rotation(value):
    """Convert positive CCW steering to Qt's clockwise screen rotation."""
    return -degrees(value)
