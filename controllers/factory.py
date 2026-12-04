from configuration import ControllerConfig
from models import load_model
from scenarios import load_track
from .commands import BaseController, VehicleCommand
from .longitudinal import AutomaticGearController, ProportionalSpeedController
from .pure_pursuit import PurePursuitController


class CombinedController(BaseController):
    def __init__(self, lateral, longitudinal, gear_controller=None):
        self._lateral = lateral
        self._longitudinal = longitudinal
        self._gear_controller = gear_controller

    def reset(self):
        for controller in (self._lateral, self._longitudinal, self._gear_controller):
            if (reset := getattr(controller, "reset", None)) is not None:
                reset()

    def compute(self, sim_time: float, vehicle_state=None) -> VehicleCommand:
        steering = self._lateral.compute(sim_time, vehicle_state)
        gear = None
        if self._gear_controller is not None and vehicle_state is not None:
            gear = self._gear_controller.compute(sim_time, vehicle_state.engine_speed, vehicle_state.current_gear)
        if steering is None:
            return VehicleCommand(0.0, 0.0, 0.0, gear)
        throttle, brake = self._longitudinal.compute(vehicle_state.vx)
        return VehicleCommand(throttle, brake, steering, gear)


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
    gear_controller = AutomaticGearController(config.gear_controller) if config.gear_controller.enabled else None
    return CombinedController(lateral, longitudinal, gear_controller)
