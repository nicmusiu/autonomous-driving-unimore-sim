from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class VehicleGeometry:
    wheelbase: float
    lf: float
    lr: float
    front_track: float
    rear_track: float


@dataclass(frozen=True)
class MassProperties:
    mass: float
    chassis_mass: float
    Izz: float


@dataclass(frozen=True)
class ReferencePoints:
    chassis_origin: tuple[float, float, float]
    center_of_mass: tuple[float, float, float]
    front_axle: tuple[float, float, float]
    rear_axle: tuple[float, float, float]


@dataclass(frozen=True)
class SteeringParameters:
    ratio: float
    command_min: float
    command_max: float


@dataclass(frozen=True)
class TireParameters:
    unloaded_radius: float


@dataclass(frozen=True)
class FMUInput:
    name: str
    type: str
    default: float | int
    command: str | None = None


@dataclass(frozen=True)
class CollisionBox:
    length: float
    width: float
    offset_x: float = 0.0
    offset_y: float = 0.0


@dataclass(frozen=True)
class CRGCalibration:
    fmu_road: str
    parameters: dict[str, str]
    mass: float
    com_x: float
    front_hub: tuple[float, float, float]
    rear_hub: tuple[float, float, float]
    front_contact_offset: float
    rear_contact_offset: float


@dataclass(frozen=True)
class CRGConfig:
    road_file: Path
    library: Path


@dataclass(frozen=True)
class ExternalResources:
    working_directory: Path | None = None
    tire_directory: Path | None = None


@dataclass(frozen=True)
class Visualization:
    vehicle_height: float = 1.1
    mesh_path: Path | None = None
    mesh_wheelbase: float | None = None
    mesh_front_axle_x: float | None = None
    mesh_ground_offset: float | None = None
    mesh_com_z: float | None = None
    mesh_front_track: float | None = None
    mesh_rear_track: float | None = None
    sprite_path: Path | None = None


@dataclass(frozen=True)
class EngineSound:
    engine_path: Path
    reference_rpm: float = 1000.0
    volume: float = 0.3


@dataclass(frozen=True)
class ModelData:
    """Static vehicle parameters in SI units, with chassis-local reference points."""

    name: str
    geometry: VehicleGeometry
    mass_properties: MassProperties
    reference_points: ReferencePoints
    steering: SteeringParameters
    tires: TireParameters
    fmu_inputs: tuple[FMUInput, ...] | None = None
    collision_box: CollisionBox | None = None
    crg_calibration: CRGCalibration | None = None
    fmu_path: Path | None = None
    crg: CRGConfig | None = None
    external_resources: ExternalResources = ExternalResources()
    visualization: Visualization = Visualization()
    audio: EngineSound | None = None
