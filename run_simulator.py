#!/usr/bin/env python3
import argparse
from contextlib import ExitStack
from pathlib import Path

from zmq import ZMQError

from communication.remote_controller import RemoteController
from communication.telemetry_publisher import TelemetryPublisher
from configuration import ReferencePose, load_config, override
from controllers.factory import make_controller
from simulator.vehicle_run import run_vehicle
from scenarios import load_track
from scenarios.initial_pose import resolve_initial_pose
from scenarios.projection import TrackProjection


def main():
    parser = argparse.ArgumentParser(description="Run the headless FMU simulation.")
    parser.add_argument("--config", default="config/simulation.json", help="Path to shared JSON configuration")
    parser.add_argument("--endpoint")
    parser.add_argument("--connection-timeout-ms", type=int)
    parser.add_argument("--response-timeout-ms", type=int)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--real-time", action=argparse.BooleanOptionalAction, help="Pace FMU steps against wall-clock time")
    parser.add_argument("--telemetry", action=argparse.BooleanOptionalAction, help="Enable or disable telemetry")
    parser.add_argument("--telemetry-endpoint", help="TCP address to bind for telemetry publishing")
    parser.add_argument("--telemetry-period", type=float, help="Publication period in simulation seconds")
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
        telemetry = override(
            config.telemetry, enabled=enabled, endpoint=args.telemetry_endpoint, period=args.telemetry_period,
        )
        override(config, simulation=simulation, controller=settings, telemetry=telemetry).validate_timing(
            include_telemetry=telemetry.enabled or config.scenario is not None,
        )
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
            if settings.mode == "remote":
                controller = RemoteController(
                    settings.endpoint, connection_timeout_ms=settings.connection_timeout_ms,
                    response_timeout_ms=settings.response_timeout_ms,
                )
                stack.callback(controller.close)
            else:
                controller = make_controller(settings, model_config=config.model, scenario=config.scenario, track=track)
            publisher = stack.enter_context(TelemetryPublisher(telemetry.endpoint)) if telemetry.enabled else None
            run_vehicle(
                controller, simulation.csv,
                telemetry_callback=publisher.publish if publisher is not None else None,
                dt_telemetry=telemetry.period if publisher is not None or tracking_projection is not None else None,
                tracking_projection=tracking_projection,
                real_time=simulation.real_time, archive=simulation.fmu_path, duration=simulation.duration,
                fmu_step=simulation.fmu_step, controller_period=settings.period, initial_pose=initial_pose,
            )
    except (RuntimeError, ValueError, OSError, ZMQError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
