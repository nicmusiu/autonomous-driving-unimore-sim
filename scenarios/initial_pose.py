from math import isfinite

from configuration import PlanarPose, ReferencePose

from .track import TrackData


def resolve_initial_pose(
    pose: PlanarPose | ReferencePose | None, track: TrackData | None = None,
) -> PlanarPose | None:
    """Resolve one point from validated track data whose yaw is already in radians."""
    if not isinstance(pose, ReferencePose):
        return pose
    if track is None:
        raise ValueError("Reference trajectory initialization requires loaded track data")
    index = pose.reference_index
    if index >= len(track.x):
        raise ValueError(f"initial_pose.reference_index {index} is out of range for {len(track.x)} reference points")
    if track.yaw is None:
        raise ValueError("Reference trajectory initialization requires the track's Yaw array")
    if index >= len(track.y) or index >= len(track.yaw):
        raise ValueError(f"Reference point {index} is missing a position or yaw value")
    x, y, yaw = float(track.x[index]), float(track.y[index]), float(track.yaw[index])
    if not all(isfinite(value) for value in (x, y, yaw)):
        raise ValueError(f"Reference point {index} must have finite x, y, and yaw values")
    return PlanarPose(x, y, yaw)
