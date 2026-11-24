from math import degrees, isfinite, tau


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
