#!/usr/bin/env python3
import argparse

from zmq import ZMQError

from communication.telemetry_subscriber import TelemetrySubscriber
from configuration import load_config, override
from models import load_model
from scenarios import load_track
from scenarios.collision_walls import CollisionWalls
from visualization.telemetry_buffer import TelemetryBuffer


def main():
    parser = argparse.ArgumentParser(description="Monitor vehicle telemetry in a desktop dashboard.")
    parser.add_argument("--config", help="Path to shared YAML configuration")
    parser.add_argument("--endpoint", help="Telemetry TCP endpoint")
    parser.add_argument("--history-size", type=int, help="Maximum samples retained for plots")
    parser.add_argument("--stale-after", type=float, help="Seconds without a sample before marking it stale")
    args = parser.parse_args()

    try:
        config = load_config(args.config)
        gui = override(config.gui, history_size=args.history_size, stale_after=args.stale_after)
        telemetry = override(config.telemetry, endpoint=args.endpoint)
        history = TelemetryBuffer(gui.history_size, gui.stale_after)
        track = (
            load_track(config.scenario.track_file, yaw_unit=config.scenario.yaw_unit)
            if config.scenario is not None else None
        )
        model = load_model(config.model.model_file) if config.model is not None else None
        collision = config.collision
        walls = (
            CollisionWalls(track.x_right, track.y_right, collision.wall_thickness,
                           stiffness=collision.stiffness, damping=collision.damping,
                           friction_coefficient=collision.friction_coefficient,
                           friction_velocity_epsilon=collision.friction_velocity_epsilon)
            if track is not None and collision.enabled else None
        )
        from PySide6.QtWidgets import QApplication
        from visualization.dashboard import TelemetryDashboard
    except ValueError as error:
        parser.error(str(error))
    except ModuleNotFoundError as error:
        if error.name in {"PySide6", "pyqtgraph"}:
            parser.error('Install GUI dependencies with python -m pip install -e ".[gui]"')
        raise

    app = QApplication([])
    try:
        with TelemetrySubscriber(telemetry.endpoint) as subscriber:
            window = TelemetryDashboard(
                subscriber, history, refresh_rate=gui.refresh_rate, track=track, model=model,
                walls=walls, show_collision_box=gui.show_collision_box,
                view_mode=gui.view_mode, vehicle_height=gui.vehicle_height,
            )
            window.show()
            return app.exec()
    except (ValueError, ZMQError) as error:
        parser.error(str(error))
    except ModuleNotFoundError as error:
        if error.name == "OpenGL":
            parser.error('Install 3D GUI dependencies with python -m pip install -e ".[gui]"')
        raise


if __name__ == "__main__":
    raise SystemExit(main())
