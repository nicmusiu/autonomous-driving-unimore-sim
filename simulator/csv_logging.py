from dataclasses import dataclass
from math import isfinite

from configuration import step_count
from yaml_config import read_yaml


DEFAULT_COLUMNS = {
    "sim_time": "t [s]",
    "longitudinal_velocity": "vx [m/s]",
    "lateral_velocity": "vy [m/s]",
    "engine_speed": "rpm [rad/s]",
    "current_gear": "gear [1]",
    **{f"wheel_angular_velocities.{i}": f"omega_{wheel} [rad/s]"
       for i, wheel in enumerate(("fl", "fr", "rl", "rr"), 1)},
    "position_x": "x [m]",
    "position_y": "y [m]",
    "chassis_x": "x_chassis [m]",
    "chassis_y": "y_chassis [m]",
    "rear_axle_x": "x_ra [m]",
    "rear_axle_y": "y_ra [m]",
    "yaw": "psi [rad]",
    "yaw_rate": "r [rad/s]",
    "longitudinal_acceleration": "ax [m/s²]",
    "lateral_acceleration": "ay [m/s²]",
    "applied_command.throttle": "throttle [1]",
    "applied_command.brake": "brake [1]",
    "applied_command.steering": "delta_sw [rad]",
    "tracking_s": "s [m]",
    "lateral_error": "ey [m]",
    "heading_error": "epsi [rad]",
    "tat_ms": "tat [ms]",
    "CPUtime": "cpu [s]",
    "EventCounter": "events [1]",
}


@dataclass(frozen=True)
class LoggingConfig:
    sample_period: float
    columns: tuple[tuple[str, str], ...]
    additional_signals: tuple[tuple[str, str], ...] = ()
    optional_telemetry_signals: tuple[str, ...] = ()


def load_logging_config(path, dt_fmu):
    """Read the ordered CSV column mask and check its acquisition grid."""
    try:
        data = {} if path is None else read_yaml(path)
        if not isinstance(data, dict):
            raise ValueError("Logging settings must be a YAML mapping")
        if unknown := data.keys() - {"sample_period", "signals", "additional_signals", "optional_telemetry_signals"}:
            raise ValueError(f"Unknown logging setting {min(unknown)!r}")
        period = data.get("sample_period", 0.02)
        if type(period) not in (int, float) or not isfinite(period) or period <= 0:
            raise ValueError("sample_period must be a positive finite number")
        step_count(period, dt_fmu, "sample_period")
        columns = data.get("signals", DEFAULT_COLUMNS)
        if columns is None:
            columns = {}  # A fully commented signals block retains only mandatory time.
        if not isinstance(columns, dict):
            raise ValueError("signals must map internal names to CSV column aliases")
        if "sim_time" not in columns:
            columns = {"sim_time": DEFAULT_COLUMNS["sim_time"], **columns}
        additional = data.get("additional_signals")
        if additional is None:
            additional = {}
        if not isinstance(additional, dict):
            raise ValueError("additional_signals must map exact FMU variable names to CSV aliases")
        for name in additional:
            if not name.strip():
                raise ValueError("additional_signals requires nonempty FMU variable names")
        optional = data.get("optional_telemetry_signals", [])
        if not isinstance(optional, list) or any(not isinstance(name, str) or not name.strip()
                                                for name in optional):
            raise ValueError("optional_telemetry_signals must list exact FMU variable names")
        aliases = set()
        for signal in columns:
            if signal not in DEFAULT_COLUMNS:
                raise ValueError(f"Unknown CSV signal {signal!r}")
        for signal, alias in (*columns.items(), *additional.items()):
            if not isinstance(alias, str) or not alias.strip() or "\n" in alias or "\r" in alias:
                raise ValueError(f"CSV alias for {signal!r} must be a nonempty single-line string")
            if alias in aliases:
                raise ValueError(f"Duplicate CSV alias {alias!r}")
            aliases.add(alias)
        return LoggingConfig(float(period), tuple(columns.items()), tuple(additional.items()), tuple(dict.fromkeys(optional)))
    except (ValueError, OSError, OverflowError) as error:
        raise ValueError(f"Invalid logging configuration ({path or 'defaults'}): {error}") from error


def csv_value(signal, state, outputs, tat_ms):
    if signal == "tat_ms":
        value = tat_ms
    elif signal in outputs:
        value = outputs[signal]
    elif signal.startswith("applied_command."):
        value = getattr(state.applied_command, signal.split(".")[1])
    elif signal.startswith("wheel_angular_velocities."):
        value = state.wheel_angular_velocities[int(signal[-1]) - 1]
    else:
        value = getattr(state, signal)
    return value if value is not None and isfinite(value) else None
