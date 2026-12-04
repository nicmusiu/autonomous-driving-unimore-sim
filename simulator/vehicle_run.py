from csv import writer
from dataclasses import replace
from math import atan2, isfinite

import numpy as np

from collision_engine import RectangleBody
from communication.messages import POSE_HEIGHT, POSE_ROTATION
from configuration import CollisionConfig, PlanarPose
from models import load_model
from scenarios.collision_walls import CollisionWalls

from .csv_logging import csv_value, load_logging_config
from .fmu_wrapper import FMUWrapper
from .simulation_engine import SimulationEngine

FMU_DIAGNOSTICS = ("CPUtime", "EventCounter")
COLLISION_PORTS = tuple(f"{name}[{i}]" for name in ("collisionForces", "collisionTorques") for i in (1, 2, 3))

_VELOCITY_SENSOR = "vehicle.body.sensors.velocitySensor"
_SENSOR_FRAME = f"{_VELOCITY_SENSOR}.frame_a"
_COM_POSITION = tuple(f"totalMass.r_cm_0[{i}]" for i in (1, 2, 3))
_POSE_3D = {
    POSE_HEIGHT: _COM_POSITION[2],
    # FMI T maps world to body. Transpose it for the renderer's body-to-world transform.
    **dict(zip(POSE_ROTATION, (
        f"vehicle.motion.chassisFrame.R.T[{col},{row}]" for row in (1, 2, 3) for col in (1, 2, 3)
    ), strict=True)),
}
_SENSOR_POSITION = tuple(f"{_SENSOR_FRAME}.r_0[{i}]" for i in (1, 2, 3))
_SENSOR_ROTATION = tuple(f"{_SENSOR_FRAME}.R.T[{i},{j}]" for j in (1, 2, 3) for i in (1, 2, 3))
_SENSOR_VELOCITY = tuple(f"{_VELOCITY_SENSOR}.v[{i}]" for i in (1, 2, 3))
_SENSOR_ANGULAR_VELOCITY = tuple(f"{_SENSOR_FRAME}.R.w[{i}]" for i in (1, 2, 3))
_ACTUATOR_POSITION = tuple(f"vehicle.body.externalCollisionForce.frame_b.r_0[{i}]" for i in (1, 2, 3))

state_variables = {
    "longitudinal_velocity": "vehicle.body.sensors.velocitySensor.v[1]",
    "engine_speed": "controlBus.engineBus.speed",
    "current_gear": "controlBus.transmissionControlBus.currentGear",
    "wheel_angular_velocities": tuple(f"controlBus.wheel_{i}.hubData.w" for i in range(1, 5)),
    "position_x": "totalMass.r_cm_0[1]",
    "position_y": "totalMass.r_cm_0[2]",
    "chassis_x": "vehicle.motion.chassisFrame.r_0[1]",
    "chassis_y": "vehicle.motion.chassisFrame.r_0[2]",
    # The geometry diagnostic verified wheel 3 as rear-left and wheel 4 as rear-right.
    "rear_wheel_centers": tuple(
        tuple(f"vehicle.wheel_{wheel}.wheelBus.hubData.hubFrame.r_0[{axis}]" for axis in (1, 2))
        for wheel in (3, 4)
    ),
    "yaw_matrix": ("vehicle.motion.chassisFrame.R.T[1,1]", "vehicle.motion.chassisFrame.R.T[1,2]"),
    "lateral_velocity": "vehicle.body.sensors.velocitySensor.v[2]",
    "yaw_rate": "vehicle.motion.chassisFrame.R.w[3]",
    "longitudinal_acceleration": "vehicle.body.sensors.accelerationSensor.a[1]",
    "lateral_acceleration": "vehicle.body.sensors.accelerationSensor.a[2]",
}


def planar_initial_parameters(pose: PlanarPose | None):
    """Map the chassis pose for the supplied flat, ground-aligned road."""
    if pose is None:
        return None
    return {
        "vehicle.s_start": float(pose.x),
        "vehicle.w_start": float(pose.y),
        "vehicle.motion.yaw_start": float(pose.yaw),
    }


def _feedback_mapping(fmu):
    def bus_signal(name):
        return name if fmu.has_variable(name) else f"vehicle.{name}"

    return {
        **state_variables,
        "engine_speed": bus_signal(state_variables["engine_speed"]),
        "current_gear": bus_signal(state_variables["current_gear"]),
        "wheel_angular_velocities": tuple(map(bus_signal, state_variables["wheel_angular_velocities"])),
    }


_COLLISION_STATE = (
    *_COM_POSITION, *_SENSOR_POSITION, *_SENSOR_ROTATION, *_SENSOR_VELOCITY,
    *_SENSOR_ANGULAR_VELOCITY, *_ACTUATOR_POSITION, *state_variables["yaw_matrix"],
)


def _collision_inputs(values, box, walls, contact_height_offset=0.0):
    x, y, z = (values[name] for name in _COM_POSITION)
    sx, sy, sz = (values[name] for name in _SENSOR_POSITION)
    vx, vy, vz = (values[name] for name in _SENSOR_VELOCITY)
    wx, wy, wz = (values[name] for name in _SENSOR_ANGULAR_VELOCITY)
    t11, t21, t31, t12, t22, t32, t13, t23, t33 = (values[name] for name in _SENSOR_ROTATION)
    heading_x, heading_y = (values[name] for name in state_variables["yaw_matrix"])
    yaw = atan2(heading_y, heading_x)
    if not all(isfinite(values[name]) for name in _COLLISION_STATE) or (heading_x == heading_y == 0):
        raise ValueError("FMU returned invalid collision kinematics")

    # Sensor velocities are local. Transform to world and shift velocity to the total CoM.
    omega_x = t11 * wx + t21 * wy + t31 * wz
    omega_y = t12 * wx + t22 * wy + t32 * wz
    omega_z = t13 * wx + t23 * wy + t33 * wz
    world_vx = t11 * vx + t21 * vy + t31 * vz + omega_y * (z - sz) - omega_z * (y - sy)
    world_vy = t12 * vx + t22 * vy + t32 * vz + omega_z * (x - sx) - omega_x * (z - sz)
    vehicle = RectangleBody(
        (x, y), box.length, box.width, yaw=yaw, center_offset=(box.offset_x, box.offset_y),
        velocity=(world_vx, world_vy), yaw_rate=omega_z,
    )
    fx = fy = mz_com = 0.0
    active_contacts = 0
    for contact in walls.resolve(vehicle):
        if contact.force_a == (0.0, 0.0):
            continue
        fx += contact.force_a[0]
        fy += contact.force_a[1]
        mz_com += contact.moment_a
        active_contacts += 1
    if active_contacts:
        fx /= active_contacts
        fy /= active_contacts
        mz_com /= active_contacts
    # The height is common to all contacts, so these two components can use the mean force.
    mx_com = -contact_height_offset * fy
    my_com = contact_height_offset * fx
    # Preserve the resultant wrench when translating it to the FMU application point.
    ax, ay, az = (values[name] for name in _ACTUATOR_POSITION)
    mx = mx_com - (z - az) * fy
    my = my_com + (z - az) * fx
    mz = mz_com + (x - ax) * fy - (y - ay) * fx
    return dict(zip(COLLISION_PORTS, (fx, fy, 0.0, mx, my, mz), strict=True))


def run_vehicle(
    controller, csv_file, *, archive, duration, fmu_step, controller_period, initial_pose=None,
    telemetry_callback=None, logging=None, real_time=False, tracking_projection=None, startup_command=None,
    model_file=None, track=None, collision=CollisionConfig(), publish_pose_3d=False,
):
    logging = logging or load_logging_config(None, fmu_step)
    signals, aliases = zip(*logging.columns)
    additional = dict(logging.additional_signals)
    diagnostics = tuple(name for name in FMU_DIAGNOSTICS if name in signals)
    model = load_model(model_file) if model_file is not None else None
    inputs = model.fmu_inputs if model is not None else None
    collision_ports = {spec.name for spec in inputs or () if spec.name in COLLISION_PORTS}
    if collision_ports:
        if any(spec.type != "Real" or spec.command is not None
               for spec in inputs if spec.name in collision_ports):
            raise ValueError("Collision load ports must be Real inputs reserved for collision loads")
        inputs = tuple(replace(spec, default=0.0) if spec.name in collision_ports else spec for spec in inputs)
    fmu = FMUWrapper(archive, initial_parameters=planar_initial_parameters(initial_pose), inputs=inputs)
    pose_signals = (_POSE_3D if telemetry_callback is not None and publish_pose_3d
                    and all(fmu.has_variable(name) for name in _POSE_3D.values()) else {})
    step_inputs = None
    step_output_names = ()
    if collision_ports:
        zero_loads = dict.fromkeys(collision_ports, 0.0)

        def step_inputs(_values):
            return zero_loads

        if collision.enabled:
            if collision_ports != set(COLLISION_PORTS):
                raise ValueError("Collision response requires all three force and all three torque inputs")
            if track is None or model.collision_box is None:
                raise ValueError("Collision response requires a configured track and vehicle collision_box")
            walls = CollisionWalls(track.x_right, track.y_right, collision.wall_thickness,
                                   stiffness=collision.stiffness, damping=collision.damping,
                                   friction_coefficient=collision.friction_coefficient,
                                   friction_velocity_epsilon=collision.friction_velocity_epsilon)
            step_output_names = _COLLISION_STATE
            fmu.prepare_outputs(step_output_names)

            def step_inputs(values):
                return _collision_inputs(values, model.collision_box, walls, collision.contact_height_offset)
    bindings = tuple((spec.name, spec.command) for spec in inputs or () if spec.command is not None)

    def command_inputs(command):
        return {name: value for name, field in bindings if (value := getattr(command, field)) is not None}

    if additional:
        try:
            fmu.prepare_outputs(additional)
        except (ValueError, TypeError) as error:
            raise ValueError(f"Invalid additional_signals configuration: {error}") from error
    with open(csv_file, "w", newline="", encoding="utf-8") as stream:
        csv = writer(stream, lineterminator="\n")
        csv.writerow((*aliases, *additional.values()))

        def additional_values(outputs):
            return {name: value if isfinite(value) else None
                    for name in additional if (value := outputs[name]) is not None}

        def publish(state, extra, outputs):
            if pose_signals:
                extra.update({key: outputs[name] for key, name in pose_signals.items()
                              if isfinite(outputs[name])})
            if additional or pose_signals:
                telemetry_callback(state, additional_signals=extra)
            else:
                telemetry_callback(state)

        def acquire(state, outputs, tat_ms):
            extra = additional_values(outputs)
            timing_outputs = {name: outputs[name] for name in diagnostics}
            csv.writerow([*(csv_value(signal, state, timing_outputs, tat_ms) for signal in signals),
                          *(extra.get(name) for name in additional)])
            if telemetry_callback is not None:
                publish(state, extra, outputs)

        def publish_initial(state, outputs):
            publish(state, additional_values(outputs), outputs)

        engine = SimulationEngine(
            fmu,
            controller,
            dt_fmu=fmu_step,
            dt_controller=controller_period,
            state_variables=_feedback_mapping(fmu),
            command_inputs=command_inputs if inputs is not None else None,
            step_inputs=step_inputs,
            step_output_names=step_output_names,
            output_names=tuple(dict.fromkeys((*diagnostics, *additional, *pose_signals.values()))),
            sample_callback=acquire,
            dt_sample=logging.sample_period,
            real_time=real_time,
            tracking_projection=tracking_projection,
            startup_command=startup_command,
            startup_telemetry=publish_initial if telemetry_callback is not None else None,
        )
        result = engine.run(0.0, duration)
    tat_ms = result.tat_ms
    total_loop_time_s = result.total_loop_time_s
    n_steps = len(tat_ms)

    total_step_time_s = np.sum(tat_ms) / 1e3
    simulated_time_s = n_steps * fmu_step
    print("\nFMU doStep timing")
    print(f"Simulation time : {simulated_time_s:.3f} s")
    print(f"Steps           : {n_steps}")
    print(f"Mean TAT        : {np.mean(tat_ms):.3f} ms")
    print(f"Min TAT         : {np.min(tat_ms):.3f} ms")
    print(f"Max TAT         : {np.max(tat_ms):.3f} ms")
    print(f"Total doStep TAT: {total_step_time_s:.3f} s")
    print(f"Step size       : {fmu_step * 1e3:.3f} ms")
    print(f"RT factor       : {simulated_time_s / total_step_time_s:.3f}x")

    print("\nSimulation loop timing")
    print(f"Total wall time : {total_loop_time_s:.3f} s")
    print(f"Mean iteration  : {total_loop_time_s * 1e3 / n_steps:.3f} ms")
    print(f"RT factor       : {simulated_time_s / total_loop_time_s:.3f}x")

    return result
