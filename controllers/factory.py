from dataclasses import asdict

from configuration import ControllerConfig
from models import load_model
from scenarios import load_track
from .commands import ConstantCommandGenerator, SineCommandGenerator
from .longitudinal import ProportionalSpeedController
from .pure_pursuit import PurePursuitController


def make_controller(config: ControllerConfig, *, model_config=None, scenario=None, track=None):
    if config.type == "pure_pursuit":
        if model_config is None or scenario is None:
            raise ValueError("Pure Pursuit requires configured model and scenario sections")
        model = load_model(model_config.model_file)
        if track is None:
            track = load_track(scenario.track_file, yaw_unit=scenario.yaw_unit)
        settings = config.pure_pursuit
        speed = ProportionalSpeedController(**asdict(settings.speed_control)) if settings.speed_control is not None else None
        return PurePursuitController(
            model, track, lookahead_distance=settings.lookahead_distance, throttle=settings.throttle,
            speed_controller=speed,
        )
    if config.type == "sine":
        return SineCommandGenerator(**asdict(config.sine))
    return ConstantCommandGenerator(**asdict(config.constant))
