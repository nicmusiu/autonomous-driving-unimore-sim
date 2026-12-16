"""Shared YAML settings. This module has no runtime transport or FMU dependencies."""

from dataclasses import dataclass, fields, replace
from math import isclose, isfinite
from pathlib import Path

from collision_engine import ContactProperties
from yaml_config import read_yaml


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


def _endpoint(name, value, *, connect=False):
    if isinstance(value, str) and value.startswith("tcp://") and not any(c.isspace() for c in value):
        host, separator, port = value[6:].rpartition(":")
        if host and separator and (port == "*" or (port.isascii() and port.isdecimal() and
                                                    len(port) <= 5 and int(port) <= 65535)):
            if connect and (host in ("*", "0.0.0.0", "[::]") or port in ("*", "0")):
                raise ValueError(f"{name} requires a concrete connect address and port")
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
    real_time: bool = True
    csv: Path = Path("simulation_results.csv")
    logging_file: Path | None = None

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
class ProportionalSpeedConfig:
    target_speed: float = 5.0
    kp_throttle: float = 0.2
    kp_brake: float = 0.1
    type: str = "proportional"

    def __post_init__(self):
        if self.type != "proportional":
            raise ValueError(f"Unsupported controller.longitudinal.type: {self.type!r}")
        for name in ("target_speed", "kp_throttle", "kp_brake"):
            _number(f"controller.longitudinal.{name}", getattr(self, name), minimum=0)


@dataclass(frozen=True)
class PurePursuitConfig:
    lookahead_distance: float = 8.0
    type: str = "pure_pursuit"

    def __post_init__(self):
        if self.type != "pure_pursuit":
            raise ValueError(f"Unsupported controller.lateral.type: {self.type!r}")
        _number("controller.lateral.lookahead_distance", self.lookahead_distance, positive=True)


@dataclass(frozen=True)
class GearControllerConfig:
    enabled: bool = False
    n_gears: int = 6
    rpm_up: float = 5000
    rpm_down: float = 2000
    min_shift_time: float = 0.5

    def __post_init__(self):
        prefix = "controller.gear_controller"
        _boolean(f"{prefix}.enabled", self.enabled)
        _integer(f"{prefix}.n_gears", self.n_gears, 2**31 - 1)
        _number(f"{prefix}.rpm_up", self.rpm_up, positive=True)
        _number(f"{prefix}.rpm_down", self.rpm_down, minimum=0)
        _number(f"{prefix}.min_shift_time", self.min_shift_time, minimum=0)
        if self.rpm_down >= self.rpm_up:
            raise ValueError(f"{prefix}.rpm_down must be below rpm_up")


@dataclass(frozen=True)
class ControllerConfig:
    mode: str = "remote"
    period: float = 0.020
    endpoint: str = "tcp://127.0.0.1:5555"
    connection_timeout_ms: int = 2000
    response_timeout_ms: int = 2000
    lateral: PurePursuitConfig = PurePursuitConfig()
    longitudinal: ProportionalSpeedConfig = ProportionalSpeedConfig()

    startup_timeout: float = 30.0
    gear_controller: GearControllerConfig = GearControllerConfig()

    def __post_init__(self):
        if self.mode not in ("local", "remote"):
            raise ValueError("controller.mode must be local or remote")
        _number("controller.period", self.period, positive=True)
        _endpoint("controller.endpoint", self.endpoint)
        _integer("controller.connection_timeout_ms", self.connection_timeout_ms, 2**31 - 1)
        _integer("controller.response_timeout_ms", self.response_timeout_ms, 2**31 - 1)
        _number("controller.startup_timeout", self.startup_timeout, positive=True)


@dataclass(frozen=True)
class TelemetryConfig:
    enabled: bool = False
    endpoint: str = "tcp://127.0.0.1:5556"
    control_bind_endpoint: str | None = None
    control_connect_endpoint: str | None = None

    def __post_init__(self):
        _boolean("telemetry.enabled", self.enabled)
        _endpoint("telemetry.endpoint", self.endpoint)
        if self.control_bind_endpoint is not None:
            _endpoint("telemetry.control_bind_endpoint", self.control_bind_endpoint)
        if self.control_connect_endpoint is not None:
            _endpoint("telemetry.control_connect_endpoint", self.control_connect_endpoint, connect=True)


@dataclass(frozen=True)
class GUIConfig:
    refresh_rate: float = 30.0
    history_size: int = 2000
    stale_after: float = 1.0
    show_collision_box: bool = False
    view_mode: str = "2D"
    vehicle_height: float = 1.1
    mesh_path: Path | None = None
    mesh_wheelbase: float | None = None
    mesh_front_axle_x: float | None = None
    mesh_ground_offset: float | None = None
    mesh_com_z: float | None = None
    road_color: str = "standard"
    road_wireframe: bool = False
    road_spacing_u: float = 0.60
    road_spacing_v: float = 0.10
    residual_sigma_u: float = 1.5
    residual_sigma_v: float = 0.40
    residual_range_mm: float = 30.0

    def __post_init__(self):
        # Qt timers accept signed 32-bit milliseconds with a minimum interval of 1 ms.
        _number("gui.refresh_rate", self.refresh_rate, minimum=1000 / (2**31 - 1), maximum=1000)
        _integer("gui.history_size", self.history_size)
        _number("gui.stale_after", self.stale_after, positive=True)
        _boolean("gui.show_collision_box", self.show_collision_box)
        if self.view_mode not in ("2D", "3D"):
            raise ValueError('gui.view_mode must be "2D" or "3D"')
        _number("gui.vehicle_height", self.vehicle_height, positive=True)
        _boolean("gui.road_wireframe", self.road_wireframe)
        if self.road_color not in ("none", "standard", "absolute", "relative", "residual"):
            raise ValueError("gui.road_color must be none, standard, absolute, relative or residual")
        _number("gui.road_spacing_u", self.road_spacing_u, positive=True)
        _number("gui.road_spacing_v", self.road_spacing_v, positive=True)
        for name in ("residual_sigma_u", "residual_sigma_v", "residual_range_mm"):
            _number(f"gui.{name}", getattr(self, name), positive=True)
        if self.mesh_com_z is not None:
            _number("gui.mesh_com_z", self.mesh_com_z)
        for name in ("mesh_wheelbase", "mesh_front_axle_x", "mesh_ground_offset"):
            if (value := getattr(self, name)) is not None:
                _number(f"gui.{name}", value, positive=name != "mesh_front_axle_x")


@dataclass(frozen=True)
class OpponentConfig:
    name: str
    initial_s: float
    speed: float
    lateral_offset: float

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("Opponent name must be a nonempty string")
        _number("opponent.initial_s", self.initial_s)
        _number("opponent.speed", self.speed, minimum=0)
        _number("opponent.lateral_offset", self.lateral_offset)


@dataclass(frozen=True)
class OpponentsConfig:
    enabled: bool = False
    control_endpoint: str | None = None
    vehicles: tuple[OpponentConfig, ...] = ()

    def __post_init__(self):
        _boolean("opponents.enabled", self.enabled)
        if self.control_endpoint is not None:
            _endpoint("opponents.control_endpoint", self.control_endpoint)
        names = {vehicle.name for vehicle in self.vehicles}
        if len(names) != len(self.vehicles):
            raise ValueError("Opponent names must be unique")


@dataclass(frozen=True)
class CollisionConfig:
    enabled: bool = False
    stiffness: float = 1e6
    damping: float = 1e4
    wall_thickness: float = 0.5
    friction_coefficient: float = 0.0
    friction_velocity_epsilon: float = 0.1
    contact_height_offset: float = 0.0
    opponents: OpponentsConfig = OpponentsConfig()

    def __post_init__(self):
        _boolean("collision.enabled", self.enabled)
        _number("collision.wall_thickness", self.wall_thickness, positive=True)
        for name in ("stiffness", "damping", "friction_coefficient", "friction_velocity_epsilon",
                     "contact_height_offset"):
            if type(getattr(self, name)) not in (int, float):
                raise ValueError(f"collision.{name} must be a finite number")
        # Validate file settings with the same coefficient rules as the standalone solver.
        ContactProperties(self.stiffness, self.damping, self.friction_coefficient,
                          self.friction_velocity_epsilon, height_a=self.contact_height_offset)

    @property
    def contact_properties(self):
        """Planar pair settings. The adapter applies height to the aggregate wrench."""
        return ContactProperties(self.stiffness, self.damping, self.friction_coefficient,
                                 self.friction_velocity_epsilon)


@dataclass(frozen=True)
class ScenarioConfig:
    track_file: Path
    yaw_unit: str | None = None

    def __post_init__(self):
        if self.yaw_unit not in (None, "rad", "deg"):
            raise ValueError("scenario.yaw_unit must be 'rad', 'deg', or null")


@dataclass(frozen=True)
class CRGConfig:
    road_file: Path
    library: Path
    tire_directory: Path


@dataclass(frozen=True)
class ModelConfig:
    model_file: Path
    crg: CRGConfig | None = None


@dataclass(frozen=True)
class Configuration:
    simulation: SimulationConfig = SimulationConfig()
    initial_pose: PlanarPose | ReferencePose | None = None
    controller: ControllerConfig = ControllerConfig()
    telemetry: TelemetryConfig = TelemetryConfig()
    gui: GUIConfig = GUIConfig()
    scenario: ScenarioConfig | None = None
    model: ModelConfig | None = None
    collision: CollisionConfig = CollisionConfig()
    collision_file: Path | None = None

    def runtime_bind_endpoint(self):
        return self.telemetry.control_bind_endpoint or self.collision.opponents.control_endpoint

    def runtime_connect_endpoint(self):
        endpoint = self.telemetry.control_connect_endpoint or self.runtime_bind_endpoint()
        if endpoint is not None:
            _endpoint("telemetry.control_connect_endpoint", endpoint, connect=True)
        return endpoint

    def validate_timing(self):
        step = self.simulation.fmu_step
        step_count(self.simulation.duration, step, "simulation.duration")
        step_count(self.controller.period, step, "controller.period")


def _object(value, name, schema):
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a YAML mapping")
    unknown = value.keys() - {field.name for field in fields(schema)}
    if unknown:
        raise ValueError(f"Unknown field {name}.{min(unknown)}")
    return dict(value)


def _resolve_path(base, name, value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty path string")
    return (base / value).resolve()


def _load_collision(path):
    if path is None:
        return CollisionConfig()
    values = _object(read_yaml(path), "collision", CollisionConfig)
    opponents = _object(values.pop("opponents", {}), "opponents", OpponentsConfig)
    vehicles = opponents.pop("vehicles", [])
    if not isinstance(vehicles, list):
        raise ValueError("opponents.vehicles must be a YAML list")
    entries = []
    for index, vehicle in enumerate(vehicles):
        label = f"opponents.vehicles[{index}]"
        entry = _object(vehicle, label, OpponentConfig)
        missing = {field.name for field in fields(OpponentConfig)} - entry.keys()
        if missing:
            raise ValueError(f"{label}.{min(missing)} is required")
        entries.append(OpponentConfig(**entry))
    return CollisionConfig(**values, opponents=OpponentsConfig(**opponents, vehicles=tuple(entries)))


def load_config(path=None, *, validate_timing=True):
    if path is None:
        return Configuration()
    path = Path(path)
    try:
        root = _object(read_yaml(path), "config", Configuration)
        base = path.resolve().parent
        simulation = _object(root.get("simulation", {}), "simulation", SimulationConfig)
        for name in ("fmu_path", "csv", "logging_file"):
            if name in simulation:
                simulation[name] = _resolve_path(base, f"simulation.{name}", simulation[name])
        controller = _object(root.get("controller", {}), "controller", ControllerConfig)
        for name, schema in (
            ("lateral", PurePursuitConfig),
            ("longitudinal", ProportionalSpeedConfig),
            ("gear_controller", GearControllerConfig),
        ):
            if name in controller:
                controller[name] = schema(**_object(controller[name], f"controller.{name}", schema))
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
            crg = values.get("crg")
            if crg is not None:
                paths = _object(crg, "model.crg", CRGConfig)
                for field in fields(CRGConfig):
                    if field.name not in paths:
                        raise ValueError(f"model.crg.{field.name} is required")
                    paths[field.name] = _resolve_path(base, f"model.crg.{field.name}", paths[field.name])
                crg = CRGConfig(**paths)
                if pose is None:
                    raise ValueError("model.crg requires initial_pose")
            model = ModelConfig(_resolve_path(base, "model.model_file", values["model_file"]), crg)
        gui = _object(root.get("gui", {}), "gui", GUIConfig)
        if "mesh_path" in gui:
            gui["mesh_path"] = _resolve_path(base, "gui.mesh_path", gui["mesh_path"])
        if "collision" in root:
            raise ValueError("Move collision settings to the file specified by collision_file")
        collision_file = (_resolve_path(base, "collision_file", root["collision_file"])
                          if "collision_file" in root else None)
        config = Configuration(
            SimulationConfig(**simulation), pose, ControllerConfig(**controller),
            TelemetryConfig(**_object(root.get("telemetry", {}), "telemetry", TelemetryConfig)),
            GUIConfig(**gui),
            scenario,
            model,
            _load_collision(collision_file),
            collision_file,
        )
        if validate_timing:
            config.validate_timing()
        return config
    except (OSError, ValueError, OverflowError) as error:
        raise ValueError(f"Invalid configuration {path}: {error}") from error


def override(section, **values):
    """Apply CLI values supplied explicitly, including False and zero."""
    return replace(section, **{key: value for key, value in values.items() if value is not None})
