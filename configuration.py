"""Shared JSON settings. This module has no runtime transport or FMU dependencies."""

import json
from dataclasses import dataclass, fields, replace
from math import isclose, isfinite
from pathlib import Path


def _number(name, value, *, minimum=None, maximum=None, positive=False):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if positive and value <= 0:
        raise ValueError(f"{name} must be positive")
    if maximum is not None and not minimum <= value <= maximum:
        raise ValueError(f"{name} must be in [{minimum}, {maximum}]")
    if minimum is not None and value < minimum:
        raise ValueError(f"{name} must be at least {minimum}")


def _boolean(name, value):
    if type(value) is not bool:
        raise ValueError(f"{name} must be a boolean")


def _integer(name, value, maximum=None):
    if type(value) is not int or value < 1 or (maximum is not None and value > maximum):
        raise ValueError(f"{name} must be a positive integer" + (f" up to {maximum}" if maximum else ""))


def _endpoint(name, value):
    if isinstance(value, str) and value.startswith("tcp://") and not any(c.isspace() for c in value):
        host, separator, port = value[6:].rpartition(":")
        if host and separator and (port == "*" or (port.isascii() and port.isdecimal() and
                                                    len(port) <= 5 and int(port) <= 65535)):
            return
    raise ValueError(f"{name} must be a tcp://host:port endpoint")


def step_count(duration, dt_fmu, label):
    ratio = duration / dt_fmu
    if isfinite(ratio):
        count = round(ratio)
        if count > 0 and isclose(ratio, count, rel_tol=0.0, abs_tol=1e-9):
            return count
    raise ValueError(f"{label} must be a positive integer multiple of dt_fmu")


@dataclass(frozen=True)
class SimulationConfig:
    fmu_path: Path = Path(__file__).with_name("SportsCarUnimore.fmu")
    duration: float = 10.0
    fmu_step: float = 0.001
    real_time: bool = False
    csv: Path = Path("simulation_results.csv")

    def __post_init__(self):
        _number("simulation.duration", self.duration, positive=True)
        _number("simulation.fmu_step", self.fmu_step, positive=True)
        _boolean("simulation.real_time", self.real_time)


@dataclass(frozen=True)
class PlanarPose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def __post_init__(self):
        for field in fields(self):
            _number(f"initial_pose.{field.name}", getattr(self, field.name))


@dataclass(frozen=True)
class ReferencePose:
    reference_index: int

    def __post_init__(self):
        if type(self.reference_index) is not int or self.reference_index < 0:
            raise ValueError("initial_pose.reference_index must be a nonnegative integer")


@dataclass(frozen=True)
class ConstantConfig:
    throttle: float = 1.0
    brake: float = 0.0
    steering: float = 0.0

    def __post_init__(self):
        _number("controller.constant.throttle", self.throttle, minimum=0, maximum=1)
        _number("controller.constant.brake", self.brake, minimum=0, maximum=1)
        _number("controller.constant.steering", self.steering)


@dataclass(frozen=True)
class SineConfig:
    throttle: float = 0.4
    brake: float = 0.0
    amplitude: float = 2.0
    frequency: float = 0.1
    phase: float = 0.0
    offset: float = 0.0

    def __post_init__(self):
        _number("controller.sine.throttle", self.throttle, minimum=0, maximum=1)
        _number("controller.sine.brake", self.brake, minimum=0, maximum=1)
        for name in ("amplitude", "frequency"):
            _number(f"controller.sine.{name}", getattr(self, name), minimum=0)
        for name in ("phase", "offset"):
            _number(f"controller.sine.{name}", getattr(self, name))


@dataclass(frozen=True)
class ProportionalSpeedConfig:
    target_speed: float = 5.0
    kp_throttle: float = 0.2
    kp_brake: float = 0.1

    def __post_init__(self):
        for field in fields(self):
            _number(f"controller.pure_pursuit.speed_control.{field.name}", getattr(self, field.name), minimum=0)


@dataclass(frozen=True)
class PurePursuitConfig:
    lookahead_distance: float = 8.0
    throttle: float = 0.16
    speed_control: ProportionalSpeedConfig | None = None

    def __post_init__(self):
        _number("controller.pure_pursuit.lookahead_distance", self.lookahead_distance, positive=True)
        _number("controller.pure_pursuit.throttle", self.throttle, minimum=0, maximum=1)


@dataclass(frozen=True)
class ControllerConfig:
    type: str = "constant"
    mode: str = "remote"
    period: float = 0.020
    endpoint: str = "tcp://127.0.0.1:5555"
    connection_timeout_ms: int = 2000
    response_timeout_ms: int = 2000
    constant: ConstantConfig = ConstantConfig()
    sine: SineConfig = SineConfig()
    pure_pursuit: PurePursuitConfig = PurePursuitConfig()

    def __post_init__(self):
        if self.type not in ("constant", "sine", "pure_pursuit"):
            raise ValueError("controller.type must be constant, sine, or pure_pursuit")
        if self.mode not in ("local", "remote"):
            raise ValueError("controller.mode must be local or remote")
        _number("controller.period", self.period, positive=True)
        _endpoint("controller.endpoint", self.endpoint)
        _integer("controller.connection_timeout_ms", self.connection_timeout_ms, 2**31 - 1)
        _integer("controller.response_timeout_ms", self.response_timeout_ms, 2**31 - 1)


@dataclass(frozen=True)
class TelemetryConfig:
    enabled: bool = False
    period: float = 0.020
    endpoint: str = "tcp://127.0.0.1:5556"

    def __post_init__(self):
        _boolean("telemetry.enabled", self.enabled)
        _number("telemetry.period", self.period, positive=True)
        _endpoint("telemetry.endpoint", self.endpoint)


@dataclass(frozen=True)
class GUIConfig:
    refresh_rate: float = 30.0
    history_size: int = 2000
    stale_after: float = 1.0

    def __post_init__(self):
        # Qt timers accept signed 32-bit milliseconds with a minimum interval of 1 ms.
        _number("gui.refresh_rate", self.refresh_rate, minimum=1000 / (2**31 - 1), maximum=1000)
        _integer("gui.history_size", self.history_size)
        _number("gui.stale_after", self.stale_after, positive=True)


@dataclass(frozen=True)
class ScenarioConfig:
    track_file: Path
    speed_profile: str | None = None
    yaw_unit: str | None = None

    def __post_init__(self):
        if self.speed_profile is not None and (
            not isinstance(self.speed_profile, str) or not self.speed_profile.strip()
        ):
            raise ValueError("scenario.speed_profile must be a nonempty string or null")
        if self.yaw_unit not in (None, "rad", "deg"):
            raise ValueError("scenario.yaw_unit must be 'rad', 'deg', or null")


@dataclass(frozen=True)
class ModelConfig:
    model_file: Path


@dataclass(frozen=True)
class Configuration:
    simulation: SimulationConfig = SimulationConfig()
    initial_pose: PlanarPose | ReferencePose | None = None
    controller: ControllerConfig = ControllerConfig()
    telemetry: TelemetryConfig = TelemetryConfig()
    gui: GUIConfig = GUIConfig()
    scenario: ScenarioConfig | None = None
    model: ModelConfig | None = None

    def validate_timing(self, *, include_telemetry=True):
        step = self.simulation.fmu_step
        step_count(self.simulation.duration, step, "simulation.duration")
        step_count(self.controller.period, step, "controller.period")
        if include_telemetry:
            step_count(self.telemetry.period, step, "telemetry.period")


def _object(value, name, schema):
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a JSON object")
    unknown = value.keys() - {field.name for field in fields(schema)}
    if unknown:
        raise ValueError(f"Unknown field {name}.{min(unknown)}")
    return dict(value)


def _resolve_path(base, name, value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty path string")
    return (base / value).resolve()


def load_config(path=None, *, validate_timing=True):
    if path is None:
        return Configuration()
    path = Path(path)
    try:
        root = _object(json.loads(path.read_text(encoding="utf-8")), "config", Configuration)
        base = path.resolve().parent
        simulation = _object(root.get("simulation", {}), "simulation", SimulationConfig)
        for name in ("fmu_path", "csv"):
            if name in simulation:
                simulation[name] = _resolve_path(base, f"simulation.{name}", simulation[name])
        controller = _object(root.get("controller", {}), "controller", ControllerConfig)
        for name, schema in (("constant", ConstantConfig), ("sine", SineConfig), ("pure_pursuit", PurePursuitConfig)):
            if name in controller:
                values = _object(controller[name], f"controller.{name}", schema)
                if name == "pure_pursuit" and values.get("speed_control") is not None:
                    values["speed_control"] = ProportionalSpeedConfig(**_object(
                        values["speed_control"], "controller.pure_pursuit.speed_control", ProportionalSpeedConfig,
                    ))
                controller[name] = schema(**values)
        pose = root.get("initial_pose")
        if pose is not None:
            if isinstance(pose, dict) and "reference_index" in pose:
                if pose.keys() & {"x", "y", "yaw"}:
                    raise ValueError("initial_pose.reference_index cannot be combined with x, y, or yaw")
                pose = ReferencePose(**_object(pose, "initial_pose", ReferencePose))
            else:
                pose = PlanarPose(**_object(pose, "initial_pose", PlanarPose))
        scenario = root.get("scenario")
        if scenario is not None:
            values = _object(scenario, "scenario", ScenarioConfig)
            if "track_file" not in values:
                raise ValueError("scenario.track_file is required")
            values["track_file"] = _resolve_path(base, "scenario.track_file", values["track_file"])
            scenario = ScenarioConfig(**values)
        if isinstance(pose, ReferencePose) and scenario is None:
            raise ValueError("initial_pose.reference_index requires a configured scenario")
        model = root.get("model")
        if model is not None:
            values = _object(model, "model", ModelConfig)
            if "model_file" not in values:
                raise ValueError("model.model_file is required")
            model = ModelConfig(_resolve_path(base, "model.model_file", values["model_file"]))
        config = Configuration(
            SimulationConfig(**simulation), pose, ControllerConfig(**controller),
            TelemetryConfig(**_object(root.get("telemetry", {}), "telemetry", TelemetryConfig)),
            GUIConfig(**_object(root.get("gui", {}), "gui", GUIConfig)),
            scenario,
            model,
        )
        if validate_timing:
            config.validate_timing()
        return config
    except (OSError, ValueError, OverflowError) as error:
        raise ValueError(f"Invalid configuration {path}: {error}") from error


def override(section, **values):
    """Apply CLI values supplied explicitly, including False and zero."""
    return replace(section, **{key: value for key, value in values.items() if value is not None})
