from dataclasses import MISSING, fields
from math import isclose, isfinite
from pathlib import Path

from yaml_config import read_yaml

from .model import (
    CRGCalibration, CollisionBox, FMUInput, MassProperties, ModelData, ReferencePoints, SteeringParameters, TireParameters,
    CRGConfig, EngineSound, ExternalResources, VehicleGeometry, Visualization,
)


_GEOMETRY_TOLERANCE_M = 0.001


def _object(value, schema, label):
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be a YAML mapping")
    expected = {field.name for field in fields(schema)}
    missing = {field.name for field in fields(schema) if field.default is MISSING} - value.keys()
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


def _fmu_inputs(data):
    if not isinstance(data, dict):
        raise ValueError("model.fmu_inputs must be a YAML mapping")
    inputs = {}
    command_types = {"steering": "Real", "throttle": "Real", "brake": "Real", "gear": "Integer"}
    for name, spec in data.items():
        label = f"model.fmu_inputs.{name}"
        if not isinstance(name, str) or not name.strip():
            raise ValueError("FMU input names must be nonempty strings")
        if (not isinstance(spec, dict) or not {"type", "default"} <= spec.keys()
                or spec.keys() - {"type", "default", "size", "command"}):
            raise ValueError(f"{label} requires type and default, with optional size and command")
        kind, default = spec["type"], spec["default"]
        if kind not in ("Real", "Integer"):
            raise ValueError(f"{label}.type must be Real or Integer")
        command = spec.get("command")
        if command is not None and (not isinstance(command, str) or command_types.get(command) != kind):
            raise ValueError(f"{label}.command is incompatible with {kind}")
        elements = [(name, default)]
        if "size" in spec:
            size = spec["size"]
            if type(size) is not int or size < 1:
                raise ValueError(f"{label}.size must be a positive integer")
            if not isinstance(default, list) or len(default) != size:
                raise ValueError(f"{label}.default must contain {size} values")
            elements = [(f"{name}[{index}]", value) for index, value in enumerate(default, 1)]
        for element, value in elements:
            if kind == "Real":
                value = _number(value, f"{element}.default")
            elif type(value) is not int or not -(2**31) <= value < 2**31:
                raise ValueError(f"{element}.default must be a signed 32-bit integer")
            if element in inputs:
                raise ValueError(f"Duplicate FMU input {element}")
            inputs[element] = FMUInput(element, kind, value, command)
    return tuple(inputs.values())


def _crg_calibration(data):
    if data is None:
        return None
    values = dict(_object(data, CRGCalibration, "crg_calibration"))
    names = values["parameters"]
    keys = {"s", "w", "yaw", "height", "pitch", "roll", "velocity", "gear"}
    if (not isinstance(names, dict) or names.keys() != keys
            or not all(isinstance(v, str) and v.strip() for v in names.values())
            or len(set(names.values())) != len(keys)):
        raise ValueError(f"crg_calibration.parameters requires distinct FMU names for {sorted(keys)}")
    if not isinstance(values["fmu_road"], str) or not values["fmu_road"].strip():
        raise ValueError("crg_calibration.fmu_road requires the FMU's road filename")
    for key in ("mass", "com_x", "front_contact_offset", "rear_contact_offset"):
        values[key] = _number(values[key], f"crg_calibration.{key}")
    for key in ("front_hub", "rear_hub"):
        values[key] = _point(values[key], f"crg_calibration.{key}")
    if (values["mass"] <= 0 or min(values["front_hub"][1], values["rear_hub"][1]) <= 0
            or not values["rear_hub"][0] < values["com_x"] < values["front_hub"][0]):
        raise ValueError("Invalid crg_calibration mass, hub positions or CoM")
    return CRGCalibration(**values)


def _path(base, value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a nonempty path string")
    return (base / value).resolve()


def _resources(data, base):
    crg = data.get("crg")
    if crg is not None:
        paths = _object(crg, CRGConfig, "crg")
        crg = CRGConfig(**{k: _path(base, v, f"crg.{k}") for k, v in paths.items()})
    resources = _object(data.get("external_resources", {}), ExternalResources, "external_resources")
    external = ExternalResources(**{
        key: _path(base, value, f"external_resources.{key}")
        for key, value in resources.items() if value is not None
    })
    return crg, external


def _audio(data, base):
    if data is None:
        return None
    settings = _object(data, EngineSound, "audio")
    path = _path(base, settings["engine_path"], "audio.engine_path")
    rpm = _number(settings.get("reference_rpm", EngineSound.reference_rpm), "audio.reference_rpm")
    volume = _number(settings.get("volume", EngineSound.volume), "audio.volume")
    if rpm <= 0:
        raise ValueError("audio.reference_rpm must be positive")
    if not 0 <= volume <= 1:
        raise ValueError("audio.volume must be between 0 and 1")
    return EngineSound(path, rpm, volume)


def _visualization(data, base):
    settings = _object(data, Visualization, "visualization")
    values = {}
    for key, value in settings.items():
        label = f"visualization.{key}"
        if key in ("mesh_path", "sprite_path"):
            values[key] = _path(base, value, label) if value is not None else None
        elif value is not None or key == "vehicle_height":
            values[key] = _number(value, label)
            if key in ("vehicle_height", "mesh_wheelbase", "mesh_ground_offset",
                       "mesh_front_track", "mesh_rear_track") and values[key] <= 0:
                raise ValueError(f"{label} must be positive")
    return Visualization(**values)


def load_model(path) -> ModelData:
    """Load a vehicle model YAML file without changing the supplied parameters."""
    path = Path(path)
    try:
        data = _object(read_yaml(path), ModelData, "model")
        base = path.resolve().parent
        archive = data.get("fmu_path")
        if archive is not None:
            archive = _path(base, archive, "fmu_path")
        crg, resources = _resources(data, base)
        visualization = _visualization(data.get("visualization", {}), base)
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
        input_config = data.get("fmu_inputs")
        inputs = _fmu_inputs(input_config) if input_config is not None else None
        box = data.get("collision_box")
        if box is not None:
            box = _numbers(box, CollisionBox, "collision_box", signed=("offset_x", "offset_y"))
        return ModelData(name, geometry, mass, points, steering, tires, inputs, box,
                         crg_calibration=_crg_calibration(data.get("crg_calibration")), fmu_path=archive,
                         crg=crg, external_resources=resources, visualization=visualization,
                         audio=_audio(data.get("audio"), base))
    except (OSError, ValueError) as error:
        raise ValueError(f"Invalid vehicle model {path}: {error}") from error
