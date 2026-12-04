from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from math import isfinite
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from controllers import VehicleCommand
    from vehicle_state import VehicleState

# Optional telemetry keys. The matrix is row-major and maps body vectors to world.
POSE_HEIGHT = "pose.z"
POSE_ROTATION = tuple(f"pose.rotation.{row}{col}" for row in (1, 2, 3) for col in (1, 2, 3))

FRONT_WHEEL_STEERING = (
    "vehicle.frontAxle.leftLinkage.summary.phihub[3]",
    "vehicle.frontAxle.rightLinkage.summary.phihub[3]",
)


@dataclass(frozen=True)
class CommandSample:
    throttle: float
    brake: float
    steering: float
    gear: int | None = None


_FEEDBACK_FIELDS = (
    "position_x", "position_y", "yaw", "lateral_velocity", "yaw_rate",
    "longitudinal_acceleration", "lateral_acceleration",
    "chassis_x", "chassis_y", "rear_axle_x", "rear_axle_y",
    "tracking_s", "lateral_error", "heading_error",
)


@dataclass(frozen=True)
class TelemetrySample:
    """Decoded vehicle telemetry for clients independent of the simulation."""

    sim_time: float
    longitudinal_velocity: float
    engine_speed: float
    current_gear: int
    wheel_angular_velocities: tuple[float, float, float, float]
    position_x: float | None = None
    position_y: float | None = None
    yaw: float | None = None
    lateral_velocity: float | None = None
    yaw_rate: float | None = None
    longitudinal_acceleration: float | None = None
    lateral_acceleration: float | None = None
    applied_command: CommandSample | None = None
    chassis_x: float | None = None
    chassis_y: float | None = None
    rear_axle_x: float | None = None
    rear_axle_y: float | None = None
    tracking_s: float | None = None
    lateral_error: float | None = None
    heading_error: float | None = None
    additional_signals: dict[str, float | int | bool | None] | None = None
    reset_generation: int | None = None


def _encode(message):
    return json.dumps(message, allow_nan=False).encode("utf-8")


def _decode(payload):
    message = json.loads(payload)
    if not isinstance(message, dict):
        raise ValueError("Expected a JSON object")
    return message


def _number(value):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError("Expected a finite JSON number")
    return value


def encode_state(state: VehicleState | TelemetrySample, *, additional_signals=None) -> bytes:
    fields = asdict(state)
    extras = fields.pop("additional_signals", None)
    if additional_signals is not None:
        extras = additional_signals
    if extras:
        fields["additional_signals"] = extras
    if fields.get("reset_generation") is None:
        fields.pop("reset_generation", None)
    command = fields.pop("applied_command")
    for name in _FEEDBACK_FIELDS:
        if fields[name] is None or not isfinite(fields[name]):
            del fields[name]
    if command is not None:
        if command.get("gear") is None:
            command.pop("gear", None)
        fields["command"] = command
    return _encode(fields)


def decode_telemetry(payload: bytes) -> TelemetrySample:
    fields = _decode(payload)
    command_data = fields.pop("command", None)
    command = None
    if command_data is not None:
        if not isinstance(command_data, dict):
            raise ValueError("Expected a command object")
        command = CommandSample(**{name: _number(value) for name, value in command_data.items()})
        if not (0 <= command.throttle <= 1 and 0 <= command.brake <= 1):
            raise ValueError("Expected normalized command pedals")
        if command.gear is not None and (type(command.gear) is not int or not -(2**31) <= command.gear < 2**31):
            raise ValueError("Expected a signed 32-bit integer command gear")
    state = TelemetrySample(**fields)
    generation = state.reset_generation
    if generation is not None and (type(generation) is not int or generation < 0):
        raise ValueError("Expected a nonnegative ego reset generation")
    extras = state.additional_signals
    if extras is not None:
        if not isinstance(extras, dict):
            raise ValueError("Expected an additional_signals object")
        extras = {name: value if value is None or type(value) is bool else _number(value)
                  for name, value in extras.items()}
    if not isinstance(state.wheel_angular_velocities, list) or len(state.wheel_angular_velocities) != 4:
        raise ValueError("Expected four wheel angular velocities")
    if type(state.current_gear) is not int:
        raise ValueError("Expected an integer gear")
    return TelemetrySample(
        _number(state.sim_time),
        _number(state.longitudinal_velocity),
        _number(state.engine_speed),
        state.current_gear,
        tuple(_number(value) for value in state.wheel_angular_velocities),
        **{
            name: _number(value) if value is not None else None
            for name in _FEEDBACK_FIELDS if (value := getattr(state, name)) is not None
        },
        applied_command=command,
        reset_generation=generation,
        additional_signals=extras,
    )


def decode_state(payload: bytes) -> VehicleState:
    from vehicle_state import VehicleState

    fields = vars(decode_telemetry(payload)).copy()
    fields.pop("additional_signals")
    command = fields.pop("applied_command")
    if command is not None:
        from controllers import VehicleCommand

        fields["applied_command"] = VehicleCommand(**vars(command))
    return VehicleState(**fields)


def encode_command(sim_time: float, command: VehicleCommand) -> bytes:
    fields = {name: value for name, value in asdict(command).items() if value is not None}
    return _encode({"sim_time": sim_time, "command": fields})


def encode_error(message: str) -> bytes:
    return _encode({"error": message})


def decode_command(payload: bytes) -> tuple[float, VehicleCommand]:
    from controllers import VehicleCommand

    message = _decode(payload)
    if "error" in message:
        raise ValueError(f"Controller rejected request: {message['error']}")
    command = VehicleCommand(**{name: _number(value) for name, value in message["command"].items()})
    return _number(message["sim_time"]), command
