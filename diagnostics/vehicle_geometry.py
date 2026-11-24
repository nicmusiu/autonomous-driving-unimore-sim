"""Inspect vehicle geometry and steering on the local FMU without changing it."""

import argparse
import json
from math import atan2, ceil
from pathlib import Path
from xml.etree import ElementTree
from zipfile import ZipFile

import numpy as np

from configuration import PlanarPose, load_config
from diagnostics.fmu_initialization import CHASSIS, COM, VELOCITY
from main import planar_initial_parameters
from simulator import FMUWrapper


def vector(stem):
    return tuple(f"{stem}[{i}]" for i in (1, 2, 3))


def matrix(stem):
    return tuple(f"{stem}[{i},{j}]" for i in (1, 2, 3) for j in (1, 2, 3))


CHASSIS_T = matrix("vehicle.motion.chassisFrame.R.T")
SENSOR = "vehicle.body.sensors.velocitySensor"
AXLES = ("frontAxle", "rearAxle")
LINKAGES = tuple(f"vehicle.{axle}.{side}Linkage" for axle in AXLES for side in ("left", "right"))
HUBS = tuple(f"{linkage}.hubFrame.flange_a.bearingFrame" for linkage in LINKAGES)
POSITIONS = tuple(vector(f"{hub}.r_0") for hub in HUBS)
WHEEL_AXES = tuple(vector(f"vehicle.wheel_{i}.contact.findContactPoint.n_spin") for i in (1, 2, 3, 4))
CONTACT_FORWARD = tuple(vector(f"vehicle.wheel_{i}.contact.findContactPoint.n_x_Contact") for i in (1, 2, 3, 4))
BEARING_AXES = tuple(tuple(f"{hub}.R.T[1,{i}]" for i in (1, 2, 3)) for hub in HUBS)
HUB_OUTPUTS = tuple(vector(f"{linkage}.hubFrame.frameOutput.r_0") for linkage in LINKAGES)
WHEEL_CENTERS = tuple(vector(f"vehicle.wheel_{i}.wheelBus.hubData.hubFrame.r_0") for i in (1, 2, 3, 4))
ACTUATOR = "vehicle.driverEnvironment.steeringConverter.position"
STEERING = "vehicle.frontAxle.steering"
LINKAGE = f"{STEERING}.steeringLinkage"
ACTUAL = f"{STEERING}.steeringWheelModel.wheelCentre.phi"
RACK = "vehicle.frontAxle.summary.rRack"
YAW_RATE = "vehicle.motion.chassisFrame.R.w[3]"
SWEEP_SIGNALS = CHASSIS + CHASSIS_T + sum(WHEEL_AXES + CONTACT_FORWARD + BEARING_AXES + WHEEL_CENTERS, ()) + VELOCITY + (
    "steering", ACTUAL, RACK, f"{ACTUATOR}.phi", YAW_RATE,
    f"{STEERING}.steeringWheelModel.steeringColumn.phi",
)
GEOMETRY_SIGNALS = CHASSIS + COM + CHASSIS_T + sum(POSITIONS + HUB_OUTPUTS + WHEEL_CENTERS, ()) + vector(
    f"{SENSOR}.frame_a.r_0"
) + matrix(f"{SENSOR}.frame_a.R.T") + matrix("totalMass.T") + sum(
    (vector(f"vehicle.{axle}.offset") + vector(f"vehicle.{axle}.chassisFrame[1].r_0") for axle in AXLES), ()
) + sum((vector(f"{linkage}.r0WC") for linkage in LINKAGES), ())
OPTIONAL = (
    "totalMass.m", "totalMass.I_cm[3,3]", "vehicle.body.mass.m",
    "vehicle.body.mass.body.body.r_CM_InLocal", f"{SENSOR}.resolveInFrame",
    f"{STEERING}.ratio", f"{ACTUATOR}.exact", f"{ACTUATOR}.f_crit",
    f"{ACTUATOR}.af", f"{ACTUATOR}.bf", f"{ACTUATOR}.phi_ref", f"{ACTUATOR}.w",
    f"{LINKAGE}.pinion.flangeR.phi", f"{LINKAGE}.prismatic.s",
    f"{LINKAGE}.powerSteering.torsionBar.stiffness", f"{LINKAGE}.powerSteering.torsionBar.damping",
    f"{LINKAGE}.powerSteering.torsionBar.phi_rel", "vehicle.rearAxle.includeSteering",
    "vehicle.v_start",
) + vector("vehicle.body.mass.body.body.r_CM") + vector("vehicle.body.mass.body.body.frame_a.r_0") + matrix(
    "vehicle.body.mass.body.body.frame_a.R.T"
) + tuple(
    name for i in (1, 2, 3, 4) for name in (
        f"vehicle.wheel_{i}.rUnloaded", f"vehicle.wheel_{i}.wheelBus.tyreForces.effectiveRadius",
        f"vehicle.wheel_{i}.summary.fz", f"controlBus.wheel_{i}.hubData.w",
    )
)


def global_to_local(points, origin, world_to_local):
    return (np.asarray(points) - origin) @ np.asarray(world_to_local).T


def local_to_global(points, origin, world_to_local):
    return np.asarray(points) @ world_to_local + origin


def axle_geometry(wheels, com):
    """Compute chassis-projected dimensions from FL, FR, RL, RR wheel centers."""
    fl, fr, rl, rr = np.asarray(wheels)
    front, rear = (fl + fr) / 2, (rl + rr) / 2
    return {
        "front": front.tolist(), "rear": rear.tolist(),
        "wheelbase": float(front[0] - rear[0]),
        "lf": float(front[0] - com[0]), "lr": float(com[0] - rear[0]),
        "front_track": float(fl[1] - fr[1]), "rear_track": float(rl[1] - rr[1]),
    }


def wheel_heading(axis_world, world_to_chassis):
    """Project the wheel spin axis and recover the forward rolling direction."""
    x, y, _ = world_to_chassis @ axis_world
    if not np.isfinite([x, y]).all() or abs(y) < 1e-8:
        raise ValueError("Wheel axis has no usable lateral component")
    sign = np.sign(y)
    return atan2(-sign * x, sign * y)


def equivalent_steering(left, right, wheelbase, front_track):
    tangent = np.tan([left, right])
    denominator = wheelbase + front_track / 2 * tangent * [1, -1]
    if (not np.isfinite([wheelbase, front_track, left, right]).all()
            or max(abs(left), abs(right)) >= np.pi / 2
            or wheelbase <= 0 or front_track <= 0 or np.any(denominator <= 0)):
        raise ValueError("Invalid geometry or angles for equivalent steering")
    curvature = tangent / denominator
    return float(np.arctan(wheelbase * curvature.mean())), curvature.tolist()


def linear_fit(commands, angles):
    if len(commands) < 2 or len(commands) != len(angles) or not np.isfinite([commands, angles]).all():
        raise ValueError("Steering fit requires paired finite measurements")
    if np.ptp(commands) == 0:
        raise ValueError("Steering fit requires at least two distinct commands")
    gain, offset = np.polyfit(commands, angles, 1)
    residual = np.asarray(angles) - (gain * np.asarray(commands) + offset)
    return dict(gain=float(gain), offset=float(offset), ratio=float(1 / gain) if abs(gain) > 1e-12 else None,
                max_error=float(np.max(np.abs(residual))), rms_error=float(np.sqrt(np.mean(residual**2))),
                residuals=residual.tolist())


def inspect_metadata(archive):
    with ZipFile(archive) as file:
        model = ElementTree.fromstring(file.read("modelDescription.xml"))
    types = {node.get("name"): node[0].attrib for node in model.findall("TypeDefinitions/SimpleType")}
    selected = set(GEOMETRY_SIGNALS + SWEEP_SIGNALS + OPTIONAL)
    result = {}
    for node in model.findall("ModelVariables/ScalarVariable"):
        name = node.get("name")
        if name not in selected:
            continue
        scalar = node[0]
        attributes = types.get(scalar.get("declaredType"), {}) | scalar.attrib
        result[name] = {
            "type": scalar.tag, "causality": node.get("causality", "local"),
            "variability": node.get("variability", "continuous"),
            **{key: attributes.get(key) for key in ("unit", "start", "min", "max")},
            "description": node.get("description"), "readable": False,
        }
    return result


def read(fmu, metadata, names, *, required=True):
    missing = set(names) - metadata.keys()
    if required and missing:
        raise ValueError(f"Missing FMU diagnostic signals: {', '.join(sorted(missing))}")
    values = fmu.get_outputs([name for name in dict.fromkeys(names) if name in metadata])
    for name in values:
        metadata[name]["readable"] = True
    return values


def sample_geometry(fmu, metadata):
    values = read(fmu, metadata, GEOMETRY_SIGNALS)

    def array(names):
        return np.array([values[name] for name in names])

    origin = array(CHASSIS)
    rotation = array(CHASSIS_T).reshape(3, 3)
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-9) or np.linalg.det(rotation) < 0:
        raise ValueError("Chassis matrix is not a proper rotation")
    com = array(COM)
    wheels = np.array([array(names) for names in POSITIONS])
    local = global_to_local(wheels, origin, rotation)
    com_local = global_to_local(com, origin, rotation)
    geometry = axle_geometry(local, com_local)
    if min(geometry["wheelbase"], geometry["front_track"], geometry["rear_track"]) <= 0:
        raise ValueError("Wheel geometry does not match +X forward and +Y left")
    direct = read(fmu, metadata, OPTIONAL, required=False)
    result = geometry | {
        "chassis_origin_global": origin.tolist(), "rotation": rotation.tolist(),
        "yaw": atan2(rotation[0, 1], rotation[0, 0]),
        "com_global": com.tolist(), "com_local": com_local.tolist(),
        "wheels_global": wheels.tolist(), "wheels_local": local.tolist(),
        "front_global": ((wheels[0] + wheels[1]) / 2).tolist(),
        "rear_global": ((wheels[2] + wheels[3]) / 2).tolist(),
        "wheel_bearing_vs_output_error_m": float(np.max(np.linalg.norm(
            wheels - np.array([array(names) for names in HUB_OUTPUTS]), axis=1))),
        "wheel_bearing_vs_tyre_center_error_m": float(np.max(np.linalg.norm(
            wheels - np.array([array(names) for names in WHEEL_CENTERS]), axis=1))),
        "total_mass_frame_rotation_error": float(np.max(np.abs(array(matrix("totalMass.T")).reshape(3, 3) - rotation))),
        "sensor_local": global_to_local(array(vector(f"{SENSOR}.frame_a.r_0")), origin, rotation).tolist(),
        "sensor_orientation_error": float(np.max(np.abs(
            array(matrix(f"{SENSOR}.frame_a.R.T")).reshape(3, 3) - rotation))),
        "axle_offsets": [array(vector(f"vehicle.{axle}.offset")).tolist() for axle in AXLES],
        "axle_connector_local": [global_to_local(
            array(vector(f"vehicle.{axle}.chassisFrame[1].r_0")), origin, rotation,
        ).tolist() for axle in AXLES],
        "nominal_linkage_r0WC": [array(vector(f"{linkage}.r0WC")).tolist() for linkage in LINKAGES],
        "direct": direct,
    }
    body = "vehicle.body.mass.body.body"
    body_position_names = vector(f"{body}.frame_a.r_0")
    body_com_names = vector(f"{body}.r_CM")
    if all(name in direct for name in body_position_names + body_com_names):
        position = np.array([direct[name] for name in body_position_names])
        offset = np.array([direct[name] for name in body_com_names])
        # A zero r_CM coincides with frame_a regardless of the resolution flag.
        if not np.any(offset):
            result["chassis_body_com_global"] = position.tolist()
            result["chassis_body_com_local"] = global_to_local(position, origin, rotation).tolist()
    return result


def sample_steering(fmu, metadata):
    values = read(fmu, metadata, SWEEP_SIGNALS)
    rotation = np.array([values[name] for name in CHASSIS_T]).reshape(3, 3)
    origin = np.array([values[name] for name in CHASSIS])
    wheel_centers = np.array([[values[name] for name in wheel] for wheel in WHEEL_CENTERS])
    wheel_centers = global_to_local(wheel_centers, origin, rotation)
    angles = []
    contact_angles = []
    errors = []
    for spin, forward, bearing in zip(WHEEL_AXES, CONTACT_FORWARD, BEARING_AXES, strict=True):
        axis = np.array([values[name] for name in spin])
        local_forward = rotation @ np.array([values[name] for name in forward])
        if local_forward[0] <= 0:
            raise ValueError("Tire contact direction does not point forward in the chassis frame")
        angles.append(wheel_heading(axis, rotation))
        contact_angles.append(atan2(local_forward[1], local_forward[0]))
        errors.append(np.linalg.norm(axis - [values[name] for name in bearing]))
    return dict(
        wheels=angles, contact_wheels=contact_angles, max_spin_axis_error=float(max(errors)),
        actual=values[ACTUAL], rack=values[RACK], actuator=values[f"{ACTUATOR}.phi"],
        column=values[f"{STEERING}.steeringWheelModel.steeringColumn.phi"],
        vx=values[VELOCITY[0]], vy=values[VELOCITY[1]], yaw_rate=values[YAW_RATE],
        wheel_centers_local=wheel_centers.tolist(),
    )


def sweep(fmu, metadata, step, limit):
    prior = 0.0
    rows = []
    commands = [0, limit / 8, limit / 4, limit / 2, 3 * limit / 4, limit]
    commands += commands[-2::-1] + [-value for value in commands[1:]] + [-value for value in commands[-2::-1]]
    for command in commands:
        # Ramp to avoid conflating a step transient with the stationary geometry.
        for value in np.linspace(prior, command, ceil(0.12 / step) + 1)[1:]:
            fmu.set_inputs({"throttle": 0.0, "brake": 0.25, "steering": value})
            fmu.step(step)
        windows = []
        for _ in range(5):
            for _ in range(ceil(0.16 / step)):
                fmu.step(step)
            windows.append(sample_steering(fmu, metadata))
            if len(windows) >= 3:
                angles = [sample["wheels"] + [sample["actual"]] for sample in windows[-3:]]
                drift = float(np.max(np.ptp(angles, axis=0)))
                if drift <= 0.0002:
                    break
        rows.append(windows[-1] | {"command": command, "settled": drift <= 0.0002, "settling_drift": drift})
        prior = command
    return rows


def response_metrics(times, values):
    values = np.asarray(values)
    final = float(values[-20:].mean())
    amplitude = final - values[0]
    if abs(amplitude) < 1e-8:
        return None
    normalized = (values - values[0]) / amplitude

    def crossing(level):
        indices = np.flatnonzero(normalized >= level)
        return float(times[indices[0]]) if len(indices) else None

    low, high = crossing(0.1), crossing(0.9)
    outside = np.flatnonzero(abs(normalized - 1) > 0.02)
    first_settled = outside[-1] + 1 if len(outside) else 0
    return {
        "threshold_2_percent_s": crossing(0.02),
        "rise_10_to_90_s": None if low is None or high is None else high - low,
        "settling_2_percent_s": float(times[first_settled]) if first_settled < len(times) else None,
        "overshoot_percent": float(max(0, normalized.max() - 1) * 100),
        "max_observed_rate_rad_s": float(np.max(np.abs(np.diff(values) / np.diff(times)))),
        "final_rad": final,
    }


def step_response(fmu, metadata, step, command, geometry):
    fresh = sample_steering(fmu, metadata)
    times, actual, equivalent = [0.0], [fresh["actual"]], [0.0]
    fmu.set_inputs({"throttle": 0.0, "brake": 0.25, "steering": command})
    for index in range(1, ceil(0.7 / step) + 1):
        fmu.step(step)
        row = sample_steering(fmu, metadata)
        times.append(index * step)
        actual.append(row["actual"])
        left, right = np.array(row["wheels"][:2]) - fresh["wheels"][:2]
        equivalent.append(equivalent_steering(left, right, geometry["wheelbase"], geometry["front_track"])[0])
    return {
        "command": command, "actual": response_metrics(times, actual),
        "equivalent": response_metrics(times, equivalent),
        "samples": {"time_s": times, "actual_rad": actual, "equivalent_rad": equivalent},
    }


def rolling_check(archive, metadata, step, command):
    """Check the turn sign and velocity sensor point independently of the parked sweep."""
    fmu = FMUWrapper(archive, initial_parameters={"vehicle.v_start": 3.0})
    names = CHASSIS + CHASSIS_T + VELOCITY + (YAW_RATE,)
    try:
        fmu.initialize(0, 2)
        for index in range(ceil(0.8 / step)):
            steering = command * min((index + 1) * step / 0.12, 1)
            fmu.set_inputs({"throttle": 0.0, "brake": 0.0, "steering": steering})
            fmu.step(step)
        samples = [read(fmu, metadata, names)]
        for _ in range(2):
            fmu.step(step)
            samples.append(read(fmu, metadata, names))
    finally:
        fmu.close()
    middle = samples[1]
    world_velocity = np.array([samples[2][name] - samples[0][name] for name in CHASSIS]) / (2 * step)
    orientation = np.array([middle[name] for name in CHASSIS_T]).reshape(3, 3)
    sensor = np.array([middle[name] for name in VELOCITY])
    return {
        "command": command, "speed_xy": sensor.tolist(), "yaw_rate": middle[YAW_RATE],
        "sensor_minus_chassis_velocity_xy": (sensor - (orientation @ world_velocity)[:2]).tolist(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config")
    parser.add_argument("--output", type=Path, help="Optional local JSON report (for example in results/)")
    parser.add_argument("--max-command", type=float, default=1.0)
    parser.add_argument("--step-response", action="store_true", help="Measure a small step after the sweep")
    parser.add_argument("--rolling-check", action="store_true", help="Verify steering sign at low forward speed")
    args = parser.parse_args()
    config = load_config(args.config)
    archive, step = config.simulation.fmu_path, config.simulation.fmu_step
    metadata = inspect_metadata(archive)
    limits = metadata.get("steering", {})
    negative_limit = -float(limits["min"]) if limits.get("min") is not None else 1.0
    positive_limit = float(limits["max"]) if limits.get("max") is not None else 1.0
    if not 0 < args.max_command <= min(1.0, negative_limit, positive_limit):
        parser.error("--max-command must be positive and within the diagnostic and FMI input limits")

    poses = (PlanarPose(), PlanarPose(yaw=0.6), PlanarPose(yaw=-1.7), PlanarPose(25, -12, 1.2))
    geometries = []
    for pose in poses:
        fmu = FMUWrapper(archive, initial_parameters=planar_initial_parameters(pose))
        try:
            fmu.initialize(0, 1)
            geometry = sample_geometry(fmu, metadata)
            geometries.append(geometry)
        finally:
            fmu.close()

    base = geometries[0]
    for item in geometries:
        predicted = local_to_global(
            np.array([base["com_local"], *base["wheels_local"]]),
            np.array(item["chassis_origin_global"]), np.array(item["rotation"]),
        )
        actual = np.array([item["com_global"], *item["wheels_global"]])
        item["rigid_transform_errors_m"] = np.linalg.norm(predicted - actual, axis=1).tolist()

    fmu = FMUWrapper(archive)
    try:
        fmu.initialize(0, 30)
        rows = sweep(fmu, metadata, step, args.max_command)
        response = step_response(fmu, metadata, step, min(0.25, args.max_command / 4), base) if args.step_response else None
    finally:
        fmu.close()
    toe = np.array(rows[0]["wheels"])
    for row in rows:
        left, right = np.array(row["wheels"][:2]) - toe[:2]
        row["equivalent_mean"] = float((left + right) / 2)
        row["equivalent"], row["curvature"] = equivalent_steering(
            left, right, base["wheelbase"], base["front_track"],
        )
        row["effective_ratio"] = row["command"] / row["equivalent"] if row["command"] and row["equivalent"] else None
    core = [row for row in rows if row["settled"] and abs(row["command"]) <= args.max_command / 2]
    if len({row["command"] for row in core}) < 2:
        raise ValueError("Not enough settled command levels to estimate steering gain")
    fits = {
        key: linear_fit([row[key] for row in core], [row["equivalent"] for row in core])
        for key in ("command", "actual")
    }
    rolling = []
    if args.rolling_check:
        command = min(args.max_command, 0.25)
        rolling = [rolling_check(archive, metadata, step, value) for value in (command, -command)]
    result = dict(metadata=metadata, geometry=geometries, zero_command_toe=toe.tolist(),
                  sweep=rows, fits=fits, step_response=response, rolling_check=rolling)
    if args.output:
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Wheelbase {base['wheelbase']:.6f} m, tracks {base['front_track']:.6f}/{base['rear_track']:.6f} m")
    print(f"lf/lr {base['lf']:.6f}/{base['lr']:.6f} m; largest rigid-transform residual "
          f"{max(max(item['rigid_transform_errors_m']) for item in geometries):.3g} m")
    print(" command     actual     rack[m]       FL         FR        eq.       ratio    settled")
    for row in rows:
        ratio = "—" if row["effective_ratio"] is None else f"{row['effective_ratio']:.3f}"
        print(f"{row['command']:8.3f} {row['actual']:10.5f} {row['rack']:10.6f} "
              f"{row['wheels'][0]:10.5f} {row['wheels'][1]:10.5f} {row['equivalent']:10.5f} "
              f"{ratio:>9}    {row['settled']}")
    print(f"Command gain {fits['command']['gain']:.6f}, ratio {fits['command']['ratio']}, "
          f"RMS residual {fits['command']['rms_error']:.3g} rad")
    if response is not None and response["actual"] is not None:
        print(f"Handwheel step: rise {response['actual']['rise_10_to_90_s']} s, "
              f"2% settling {response['actual']['settling_2_percent_s']} s")
    for row in rolling:
        print(f"Rolling check at {row['command']:+.3f} rad: yaw rate {row['yaw_rate']:+.6f} rad/s")


if __name__ == "__main__":
    main()
