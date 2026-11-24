from math import atan, cos, isfinite, sin, sqrt

import numpy as np

from models import ModelData
from scenarios import TrackData

from .commands import BaseController, VehicleCommand
from .longitudinal import ProportionalSpeedController


class PurePursuitController(BaseController):
    """Fixed-lookahead lateral control about the measured rear axle midpoint."""

    def __init__(
        self, model: ModelData, track: TrackData, *, lookahead_distance: float, throttle: float,
        speed_controller: ProportionalSpeedController | None = None,
    ):
        if (
            type(lookahead_distance) not in (float, int) or not isfinite(lookahead_distance)
            or lookahead_distance <= 0
        ):
            raise ValueError("Pure Pursuit lookahead_distance must be finite and positive")
        if type(throttle) not in (float, int):
            raise ValueError("Pure Pursuit throttle must be a number between 0 and 1")
        self._throttle = VehicleCommand(throttle, 0.0, 0.0).throttle
        self._speed_controller = speed_controller
        self._lookahead_squared = float(lookahead_distance) * float(lookahead_distance)
        if not isfinite(self._lookahead_squared) or not self._lookahead_squared:
            raise ValueError("Pure Pursuit lookahead_distance is outside the usable numeric range")
        self._wheelbase = model.geometry.wheelbase
        self._steering = model.steering
        ratio, lower, upper = self._steering.ratio, self._steering.command_min, self._steering.command_max
        if not all(isfinite(v) for v in (self._wheelbase, ratio, lower, upper)) or (
            self._wheelbase <= 0 or ratio <= 0 or not lower <= 0 <= upper or lower >= upper
        ):
            raise ValueError("Invalid Pure Pursuit wheelbase, steering ratio, or command bounds")

        x, y = np.asarray(track.x), np.asarray(track.y)
        if x.ndim != 1 or x.shape != y.shape:
            raise ValueError("Pure Pursuit requires paired one-dimensional reference coordinates")
        points = np.column_stack((x, y))
        if len(points) < 2 or not np.isfinite(points).all():
            raise ValueError("Pure Pursuit requires at least two finite reference points")
        self._closed = np.array_equal(points[0], points[-1])
        if self._closed:
            points = points[:-1]
        if not np.any(points[1:] != points[:-1]):
            raise ValueError("Pure Pursuit requires distinct reference points")
        self._points = points

    def _target(self, relative, forward):
        squared_distances = np.einsum("ij,ij->i", relative, relative)
        nearest = int(np.argmin(squared_distances))
        count = len(relative) + 1 if self._closed else len(relative) - nearest
        fallback = previous = None
        for offset in range(count):
            index = (nearest + offset) % len(relative)
            point = relative[index]
            distance_squared = squared_distances[index]
            ahead = point @ forward > 1e-9
            if ahead:
                fallback = point
            if distance_squared >= self._lookahead_squared:
                if previous is not None and previous @ previous < self._lookahead_squared:
                    # Find where the segment exits the lookahead circle.
                    segment = point - previous
                    a = segment @ segment
                    b = previous @ segment
                    c = previous @ previous - self._lookahead_squared
                    target = previous + ((-b + sqrt(b * b - a * c)) / a) * segment
                    if target @ forward > 1e-9:
                        return target
                if ahead:
                    return point
            previous = point
        return None if self._closed else fallback

    def compute(self, sim_time, vehicle_state=None) -> VehicleCommand:
        if vehicle_state is None:
            raise ValueError("Pure Pursuit requires vehicle state with rear axle position and yaw")
        x, y, yaw = vehicle_state.rear_axle_x, vehicle_state.rear_axle_y, vehicle_state.yaw
        if any(value is None or not isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Pure Pursuit requires finite rear axle position and yaw")
        forward = np.array([cos(yaw), sin(yaw)])
        target = self._target(self._points - (x, y), forward)
        if target is None or target @ target <= 1e-18:
            return VehicleCommand(0.0, 0.0, 0.0)
        lateral = forward[0] * target[1] - forward[1] * target[0]
        curvature = 2 * lateral / (target @ target)
        steering = self._steering.ratio * atan(self._wheelbase * curvature)
        steering = min(max(steering, self._steering.command_min), self._steering.command_max)
        throttle, brake = (
            (self._throttle, 0.0) if self._speed_controller is None
            else self._speed_controller.compute(vehicle_state.vx)
        )
        return VehicleCommand(throttle, brake, steering)
