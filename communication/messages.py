import json
from dataclasses import asdict
from math import isfinite

from controllers import VehicleCommand
from simulator.simulation_engine import VehicleState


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


def encode_state(state: VehicleState) -> bytes:
    return _encode(asdict(state))


def decode_state(payload: bytes) -> VehicleState:
    state = VehicleState(**_decode(payload))
    if not isinstance(state.wheel_angular_velocities, list) or len(state.wheel_angular_velocities) != 4:
        raise ValueError("Expected four wheel angular velocities")
    if type(state.current_gear) is not int:
        raise ValueError("Expected an integer gear")
    return VehicleState(
        _number(state.sim_time),
        _number(state.longitudinal_velocity),
        _number(state.engine_speed),
        state.current_gear,
        tuple(_number(value) for value in state.wheel_angular_velocities),
    )


def encode_command(sim_time: float, command: VehicleCommand) -> bytes:
    return _encode({"sim_time": sim_time, "command": asdict(command)})


def encode_error(message: str) -> bytes:
    return _encode({"error": message})


def decode_command(payload: bytes) -> tuple[float, VehicleCommand]:
    message = _decode(payload)
    if "error" in message:
        raise ValueError(f"Controller rejected request: {message['error']}")
    command = VehicleCommand(**{name: _number(value) for name, value in message["command"].items()})
    return _number(message["sim_time"]), command
