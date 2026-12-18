from contextlib import chdir, nullcontext
from pathlib import Path
from math import atan2, isfinite

from collision_engine import ContactProperties, RectangleBody, resolve_collision
from communication.messages import POSE_HEIGHT, POSE_ROTATION
from configuration import CollisionConfig, PlanarPose
from models import load_model
from models.model import ExternalResources, FMUInput
from scenarios.collision_walls import CollisionWalls
from scenarios.opponents import OpponentTrajectory
from scenarios.projection import TrackProjection

from .csv_logging import load_logging_config
from .fmu_wrapper import FMUWrapper, InvalidFMUState
from .position_reset import PositionReset
from .simulation_engine import SimulationEngine
from .vehicle_output import VehicleOutput, print_timing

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

    wheel_names = tuple(map(bus_signal, state_variables["wheel_angular_velocities"]))
    return {
        **state_variables,
        "engine_speed": bus_signal(state_variables["engine_speed"]),
        "current_gear": bus_signal(state_variables["current_gear"]),
        "wheel_angular_velocities": tuple(name if fmu.has_variable(name) else None for name in wheel_names),
    }


_COLLISION_STATE = (
    *_COM_POSITION, *_SENSOR_POSITION, *_SENSOR_ROTATION, *_SENSOR_VELOCITY,
    *_SENSOR_ANGULAR_VELOCITY, *_ACTUATOR_POSITION, *state_variables["yaw_matrix"],
)


def _collision_inputs(values, box, walls, contact_height_offset=0.0, *, opponents=(), contact_settings=None):
    x, y, z = (values[name] for name in _COM_POSITION)
    sx, sy, sz = (values[name] for name in _SENSOR_POSITION)
    vx, vy, vz = (values[name] for name in _SENSOR_VELOCITY)
    wx, wy, wz = (values[name] for name in _SENSOR_ANGULAR_VELOCITY)
    t11, t21, t31, t12, t22, t32, t13, t23, t33 = (values[name] for name in _SENSOR_ROTATION)
    heading_x, heading_y = (values[name] for name in state_variables["yaw_matrix"])
    yaw = atan2(heading_y, heading_x)
    if not all(isfinite(values[name]) for name in _COLLISION_STATE) or (heading_x == heading_y == 0):
        raise InvalidFMUState("FMU returned invalid collision kinematics")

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
    for group in walls.resolve_groups(vehicle) if walls is not None else ():
        fx += sum(loads.force_a[0] for loads in group) / len(group)
        fy += sum(loads.force_a[1] for loads in group) / len(group)
        mz_com += sum(loads.moment_a for loads in group) / len(group)
    properties = (contact_settings if isinstance(contact_settings, ContactProperties)
                  else ContactProperties(**(contact_settings or {})))
    for opponent in opponents:
        loads = resolve_collision(vehicle, opponent, properties=properties)
        fx += loads.force_a[0]
        fy += loads.force_a[1]
        mz_com += loads.moment_a
    # The height is common to all contacts, so use the resultant planar force.
    mx_com = -contact_height_offset * fy
    my_com = contact_height_offset * fx
    # Preserve the resultant wrench when translating it to the FMU application point.
    ax, ay, az = (values[name] for name in _ACTUATOR_POSITION)
    mx = mx_com - (z - az) * fy
    my = my_com + (z - az) * fx
    mz = mz_com + (x - ax) * fy - (y - ay) * fx
    return dict(zip(COLLISION_PORTS, (fx, fy, 0.0, mx, my, mz), strict=True))


def run_vehicle(
    controller, csv_file, *, archive=None, duration, fmu_step, controller_period, initial_pose=None,
    telemetry_callback=None, logging=None, real_time=False, tracking_projection=None, startup_command=None,
    model_file=None, track=None, collision=CollisionConfig(), publish_pose_3d=False,
    opponent_control=None, enable_position_reset=False,
):
    logging = logging or load_logging_config(None, fmu_step)
    model = load_model(model_file) if model_file is not None else None
    if model is not None:
        if archive is not None:
            raise ValueError("Provide either a model_file or a standalone archive")
        archive = model.fmu_path
    if archive is None:
        raise ValueError("Select model.model_file with an fmu_path in model.yaml")
    resources = model.external_resources if model is not None else ExternalResources()
    crg = model.crg if model is not None else None
    if crg is not None:
        from .crg import Initializer, POSE_KEYS

        if initial_pose is None:
            raise ValueError("model.crg requires initial_pose")
        initializer = Initializer(crg, model.crg_calibration, resources)
        mapping = model.crg_calibration.parameters
        pose_names = tuple(mapping[key] for key in POSE_KEYS)
        restart = {mapping["velocity"]: 0.0, mapping["gear"]: 1}
    else:
        initializer = nullcontext(planar_initial_parameters)
        pose_names = tuple(planar_initial_parameters(PlanarPose()))
        restart = {"vehicle.v_start": 0.0, "vehicle.initialGear": 1}

    inputs = model.fmu_inputs if model is not None else None
    # Some exports open embedded relative filenames at initialization and reset.
    working = resources.working_directory
    directory = chdir(working) if working is not None else nullcontext()
    csv_file = Path(csv_file).absolute()
    with directory, initializer as parameters_for:
        fmu = FMUWrapper(archive, initial_parameters=parameters_for(initial_pose))
        mapped = {spec.name: spec for spec in inputs or () if spec.name in COLLISION_PORTS}
        zero_loads = {name: 0.0 for name in COLLISION_PORTS if fmu.has_input(name, "Real")}
        if collision.enabled:
            missing = [name for name in COLLISION_PORTS if name not in mapped or name not in zero_loads]
            if missing:
                raise ValueError("Collision response requires all three force and all three torque inputs. "
                                 "Missing model mappings or Real FMU inputs: " + ", ".join(missing))
            if any(spec.type != "Real" or spec.command is not None for spec in mapped.values()):
                raise ValueError("Collision load ports must be Real inputs reserved for collision loads")
        # Set existing loads once at initialization and on every restart, even without mappings.
        ordinary = tuple(spec for spec in inputs or () if spec.name not in mapped)
        fmu.configure_inputs(ordinary + tuple(FMUInput(name, "Real", 0.0) for name in zero_loads))
        if enable_position_reset and not all(
            fmu.has_initial_parameter(name) for name in pose_names
        ):
            print("Position reset unavailable. The FMU does not expose writable planar pose parameters.", flush=True)
            enable_position_reset = False
        pose_signals = (_POSE_3D if telemetry_callback is not None and publish_pose_3d
                        and all(fmu.has_variable(name) for name in _POSE_3D.values()) else {})
        telemetry_signals = {
            name: name for name in logging.optional_telemetry_signals
            if telemetry_callback is not None and fmu.has_variable(name)
        }
        telemetry_signals.update(pose_signals)
        opponents = collision.opponents
        enabled = opponents.enabled
        can_run_opponents = collision.enabled and bool(opponents.vehicles and (enabled or opponent_control is not None))
        box = model.collision_box if model is not None else None
        if can_run_opponents and track is None:
            raise ValueError("Opponents require a configured track reference")
        walls = CollisionWalls.from_track(track, collision) if collision.enabled else None
        step_inputs = None
        step_output_names = ()
        trajectory = None
        if walls is not None or can_run_opponents:
            if box is None:
                raise ValueError("Collision response requires a configured vehicle collision_box")
            step_output_names = _COLLISION_STATE
            fmu.prepare_outputs(step_output_names)
        if can_run_opponents:
            trajectory = OpponentTrajectory(track, box)
        bodies_time, bodies = None, ()

        def opponent_bodies(elapsed):
            nonlocal bodies_time, bodies
            if not enabled or trajectory is None:
                return ()
            if elapsed != bodies_time:
                bodies = tuple(trajectory.body(opponent, elapsed) for opponent in opponents.vehicles)
                bodies_time = elapsed
            return bodies

        def opponent_snapshot(elapsed):
            return enabled, opponent_bodies(elapsed)

        def poll_runtime():
            nonlocal enabled
            enabled = opponent_control.receive(enabled)

        if collision.enabled:
            contact_settings = collision.contact_properties

            def step_inputs(elapsed, values):
                if trajectory is not None and opponent_control is not None and not enable_position_reset:
                    poll_runtime()
                active_bodies = opponent_bodies(elapsed)
                if walls is None and not active_bodies:
                    return zero_loads
                return _collision_inputs(values, box, walls, collision.contact_height_offset,
                                         opponents=active_bodies, contact_settings=contact_settings)
        bindings = tuple((spec.name, spec.command) for spec in ordinary if spec.command is not None)

        def command_inputs(command):
            return {name: value for name, field in bindings if (value := getattr(command, field)) is not None}

        if enable_position_reset:
            if track is None or opponent_control is None or telemetry_callback is None:
                raise ValueError("Position reset requires a reference track, GUI control and telemetry")
            projection = tracking_projection if isinstance(tracking_projection, TrackProjection) else TrackProjection(track)
            # A CRG station need not share the racing line's origin or arc length.
            station_signal = None
            if crg is None:
                station_signal = next((name for name in ("S_ego", "vehicle.S_ego") if fmu.has_variable(name)), None)

            def reset_requested():
                poll_runtime()
                return opponent_control.take_reset()

            def reset_parameters(values, previous_s):
                pose = projection.reset_pose(
                    *(values[name] for name in _COM_POSITION[:2]), s_hint=values.get(station_signal),
                    fallback_s=previous_s,
                )
                parameters = parameters_for(pose)
                for name, value in restart.items():
                    if fmu.has_initial_parameter(name):
                        parameters[name] = value
                return parameters

            reset_inputs = zero_loads.copy()
            for name, command in bindings:
                reset_inputs[name] = 1 if command == "gear" else 0.0
            if fmu.has_input("gear"):
                reset_inputs["gear"] = 1

        if logging.additional_signals:
            try:
                fmu.prepare_outputs(dict(logging.additional_signals))
            except (ValueError, TypeError) as error:
                raise ValueError(f"Invalid additional_signals configuration: {error}") from error
        with open(csv_file, "w", newline="", encoding="utf-8") as stream:
            output = VehicleOutput(
                stream, logging, telemetry_callback, telemetry_signals,
                opponent_snapshot=opponent_snapshot if trajectory is not None else None,
                position_reset=enable_position_reset,
            )
            position_reset = (PositionReset(
                reset_requested, reset_parameters, reset_inputs, output.report_reset,
                (station_signal,) if station_signal is not None else (),
            ) if enable_position_reset else None)
            engine = SimulationEngine(
                fmu,
                controller,
                dt_fmu=fmu_step,
                dt_controller=controller_period,
                state_variables=_feedback_mapping(fmu),
                command_inputs=command_inputs if inputs is not None else None,
                step_inputs=step_inputs,
                step_output_names=step_output_names,
                output_names=output.output_names,
                sample_callback=output.acquire,
                dt_sample=logging.sample_period,
                real_time=real_time,
                tracking_projection=tracking_projection,
                startup_command=startup_command,
                startup_telemetry=output.publish_initial if telemetry_callback is not None else None,
                position_reset=position_reset,
            )
            result = engine.run(0.0, duration)
    print_timing(result, fmu_step)
    return result
