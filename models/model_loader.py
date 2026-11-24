import json
from dataclasses import fields
from math import isclose, isfinite
from pathlib import Path

from .model import (
    MassProperties, ModelData, ReferencePoints, SteeringParameters, TireParameters, VehicleGeometry,
)


_GEOMETRY_TOLERANCE_M = 0.001


def _object(value, schema, label):
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be a JSON object")
    expected = {field.name for field in fields(schema)}
    missing = expected - value.keys()
    if missing:
        raise ValueError(f"Missing required field {label}.{min(missing)}")
    unknown = value.keys() - expected
    if unknown:
        raise ValueError(f"Unknown field {label}.{min(unknown)}")
    return value


def _number(value, label):
    if type(value) in (int, float):
        try:
            number = float(value)
        except OverflowError:
            pass
        else:
            if isfinite(number):
                return number
    raise ValueError(f"{label} must be a finite number")


def _numbers(data, schema, label, *, signed=()):
    result = {}
    for name, value in _object(data, schema, label).items():
        field = f"{label}.{name}"
        number = _number(value, field)
        if name not in signed and number <= 0:
            raise ValueError(f"{field} must be positive")
        result[name] = number
    return schema(**result)


def _point(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{label} must contain exactly three coordinates")
    return tuple(_number(component, f"{label}[{index}]") for index, component in enumerate(value))


def _validate_geometry(geometry, points):
    front_x, rear_x, com_x = points.front_axle[0], points.rear_axle[0], points.center_of_mass[0]
    checks = (
        (geometry.wheelbase, geometry.lf + geometry.lr, "geometry.wheelbase and lf + lr"),
        (geometry.wheelbase, front_x - rear_x, "geometry.wheelbase and axle X separation"),
        (geometry.lf, front_x - com_x, "geometry.lf and front-axle-to-CoM X distance"),
        (geometry.lr, com_x - rear_x, "geometry.lr and CoM-to-rear-axle X distance"),
    )
    for nominal, measured, label in checks:
        if not isclose(nominal, measured, rel_tol=0, abs_tol=_GEOMETRY_TOLERANCE_M):
            raise ValueError(f"Inconsistent {label} (tolerance 1 mm)")


def load_model(path) -> ModelData:
    """Load a vehicle model JSON file without changing the supplied parameters."""
    path = Path(path)
    try:
        data = _object(json.loads(path.read_text(encoding="utf-8")), ModelData, "model")
        name = data["name"]
        if not isinstance(name, str) or not name.strip():
            raise ValueError("model.name must be a nonempty string")
        geometry = _numbers(data["geometry"], VehicleGeometry, "geometry")
        mass = _numbers(data["mass_properties"], MassProperties, "mass_properties")
        if mass.chassis_mass > mass.mass:
            raise ValueError("mass_properties.chassis_mass must not exceed total mass")
        points = ReferencePoints(**{
            name: _point(value, f"reference_points.{name}")
            for name, value in _object(data["reference_points"], ReferencePoints, "reference_points").items()
        })
        steering = _numbers(
            data["steering"], SteeringParameters, "steering", signed=("command_min", "command_max"),
        )
        if steering.command_min >= steering.command_max:
            raise ValueError("steering.command_min must be smaller than command_max")
        if not steering.command_min <= 0 <= steering.command_max:
            raise ValueError("The steering command interval must include zero")
        tires = _numbers(data["tires"], TireParameters, "tires")
        _validate_geometry(geometry, points)
        return ModelData(name, geometry, mass, points, steering, tires)
    except (OSError, ValueError) as error:
        raise ValueError(f"Invalid vehicle model {path}: {error}") from error
