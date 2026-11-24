from configuration import ControllerConfig
from models import load_model
from scenarios import load_track
from .commands import BaseController, VehicleCommand
from .longitudinal import ProportionalSpeedController
from .pure_pursuit import PurePursuitController


class CombinedController(BaseController):
    def __init__(self, lateral, longitudinal):
        self._lateral = lateral
        self._longitudinal = longitudinal

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        steering = self._lateral.compute(sim_time, vehicle_state)
        if steering is None:
            return VehicleCommand(0.0, 0.0, 0.0)
        throttle, brake = self._longitudinal.compute(vehicle_state.vx)
        return VehicleCommand(throttle, brake, steering)


def make_controller(config: ControllerConfig, *, model_config=None, scenario=None, track=None) -> BaseController:
    lateral_config = config.lateral
    if lateral_config.type == "pure_pursuit":
        if model_config is None or scenario is None:
            raise ValueError("Pure Pursuit requires configured model and scenario sections")
        model = load_model(model_config.model_file)
        if track is None:
            track = load_track(scenario.track_file, yaw_unit=scenario.yaw_unit)
        lateral = PurePursuitController(model, track, lookahead_distance=lateral_config.lookahead_distance)
    else:
        raise ValueError(f"Unsupported lateral controller: {lateral_config.type!r}")

    speed = config.longitudinal
    if speed.type == "proportional":
        longitudinal = ProportionalSpeedController(speed.target_speed, speed.kp_throttle, speed.kp_brake)
    else:
        raise ValueError(f"Unsupported longitudinal controller: {speed.type!r}")
    return CombinedController(lateral, longitudinal)
