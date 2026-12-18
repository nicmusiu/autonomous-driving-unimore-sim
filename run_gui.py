#!/usr/bin/env python3
import argparse
from contextlib import ExitStack, closing

from zmq import ZMQError

from communication.runtime_control import RuntimeControl
from communication.telemetry_subscriber import TelemetrySubscriber
from configuration import load_config, override
from models import load_model
from models.model import Visualization
from scenarios import load_track
from scenarios.collision_walls import WallGeometry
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
        visual = model.visualization if model is not None else Visualization()
        walls = WallGeometry.from_track(track, config.collision)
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
        with ExitStack() as stack:
            subscriber = stack.enter_context(TelemetrySubscriber(telemetry.endpoint))
            endpoint = config.runtime_connect_endpoint()
            control = stack.enter_context(RuntimeControl.connect(endpoint)) if endpoint else None
            road = None
            if gui.view_mode == "3D" and model is not None and model.crg is not None:
                from simulator.crg import Road

                crg = model.crg
                road = stack.enter_context(closing(Road(crg.road_file, crg.library)))
            audio = None
            if model is not None and model.audio is not None:
                from audio.playback import EngineAudio

                audio = EngineAudio(model.audio, gui.stale_after)
                stack.callback(audio.close)
            window = TelemetryDashboard(
                subscriber, history, refresh_rate=gui.refresh_rate, track=track, model=model,
                walls=walls, show_collision_box=gui.show_collision_box,
                view_mode=gui.view_mode, vehicle_height=visual.vehicle_height, mesh_path=visual.mesh_path,
                mesh_wheelbase=visual.mesh_wheelbase, mesh_front_axle_x=visual.mesh_front_axle_x,
                mesh_ground_offset=visual.mesh_ground_offset, mesh_com_z=visual.mesh_com_z,
                road=road, road_color=gui.road_color, road_wireframe=gui.road_wireframe,
                road_spacing=(gui.road_spacing_u, gui.road_spacing_v),
                residual_scales=(gui.residual_sigma_u, gui.residual_sigma_v),
                residual_range_mm=gui.residual_range_mm,
                opponent_control=control, audio=audio, audio_enabled=config.audio.enabled,
            )
            window.show()
            return app.exec()
    except (ValueError, OSError, ZMQError) as error:
        parser.error(str(error))
    except ModuleNotFoundError as error:
        if error.name == "OpenGL":
            parser.error('Install 3D GUI dependencies with python -m pip install -e ".[gui]"')
        raise


if __name__ == "__main__":
    raise SystemExit(main())
