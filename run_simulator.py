#!/usr/bin/env python3
import argparse
from contextlib import ExitStack
from pathlib import Path

from zmq import ZMQError

from communication.runtime_control import RuntimeControl
from communication.remote_controller import RemoteController
from communication.telemetry_publisher import TelemetryPublisher
from configuration import ReferencePose, load_config, override
from controllers.factory import make_controller
from simulator.csv_logging import load_logging_config
from simulator.vehicle_run import run_vehicle
from scenarios import load_track
from scenarios.initial_pose import resolve_initial_pose
from scenarios.projection import TrackProjection


def main():
    parser = argparse.ArgumentParser(description="Run the headless FMU simulation.")
    parser.add_argument("--config", default="config/simulation.yaml", help="Path to shared YAML configuration")
    parser.add_argument("--endpoint")
    parser.add_argument("--connection-timeout-ms", type=int)
    parser.add_argument("--response-timeout-ms", type=int)
    parser.add_argument("--csv", type=Path)
    parser.add_argument(
        "--real-time", action=argparse.BooleanOptionalAction,
        help="Override simulation.real_time (defaults to enabled). Use --no-real-time to run unpaced.",
    )
    parser.add_argument("--telemetry", action=argparse.BooleanOptionalAction, help="Enable or disable telemetry")
    parser.add_argument("--telemetry-endpoint", help="TCP address to bind for telemetry publishing")
    args = parser.parse_args()

    try:
        config = load_config(args.config, validate_timing=False)
        simulation = override(config.simulation, csv=args.csv, real_time=args.real_time)
        settings = override(
            config.controller, endpoint=args.endpoint, connection_timeout_ms=args.connection_timeout_ms,
            response_timeout_ms=args.response_timeout_ms,
        )
        enabled = args.telemetry
        if enabled is None and args.telemetry_endpoint is not None:
            enabled = True
        telemetry = override(config.telemetry, enabled=enabled, endpoint=args.telemetry_endpoint)
        override(config, simulation=simulation, controller=settings).validate_timing()
        logging = load_logging_config(simulation.logging_file, simulation.fmu_step)
        pose = config.initial_pose
        track = (
            load_track(config.scenario.track_file, yaw_unit=config.scenario.yaw_unit)
            if config.scenario is not None else None
        )
        if isinstance(pose, ReferencePose):
            initial_pose = resolve_initial_pose(pose, track)
            print("Initialization mode: reference trajectory")
            print(f"Reference index: {pose.reference_index}")
        else:
            initial_pose = resolve_initial_pose(pose)
            print(f"Initialization mode: {'FMU default' if pose is None else 'explicit pose'}")
        tracking_projection = TrackProjection(track) if track is not None else None
        with ExitStack() as stack:
            startup_command = None
            if settings.mode == "remote":
                controller = RemoteController(
                    settings.endpoint, connection_timeout_ms=settings.connection_timeout_ms,
                    response_timeout_ms=settings.response_timeout_ms,
                )
                stack.callback(controller.close)

                def startup_command(state, publish_initial):
                    print(f"Waiting for the first controller command at {settings.endpoint}", flush=True)
                    try:
                        return controller.wait_for_initial_command(state, settings.startup_timeout, publish_initial)
                    except KeyboardInterrupt:
                        parser.exit(130, "Simulation interrupted.\n")
            else:
                controller = make_controller(settings, model_config=config.model, scenario=config.scenario, track=track)
            publisher = stack.enter_context(TelemetryPublisher(telemetry.endpoint)) if telemetry.enabled else None
            opponents = config.collision.opponents
            endpoint = config.runtime_bind_endpoint()
            opponent_control = (
                stack.enter_context(RuntimeControl.bind(endpoint))
                if publisher is not None and endpoint and (track is not None or opponents.vehicles)
                else None
            )
            run_vehicle(
                controller, simulation.csv,
                telemetry_callback=publisher.publish if publisher is not None else None,
                logging=logging,
                tracking_projection=tracking_projection,
                real_time=simulation.real_time, archive=simulation.fmu_path, duration=simulation.duration,
                fmu_step=simulation.fmu_step, controller_period=settings.period, initial_pose=initial_pose,
                startup_command=startup_command,
                model_file=config.model.model_file if config.model is not None else None,
                crg=config.model.crg if config.model is not None else None,
                track=track, collision=config.collision,
                publish_pose_3d=True, opponent_control=opponent_control,
                enable_position_reset=opponent_control is not None and track is not None,
            )
    except (RuntimeError, ValueError, OSError, ZMQError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
