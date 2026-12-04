"""Compatibility imports for the original opponent control module."""

from .runtime_control import (
    FMU_WAITING,
    OPPONENTS_ENABLED,
    RESET_ATTEMPT,
    RESET_FAILED,
    RuntimeControl as OpponentControl,
    opponent_pose_keys,
)

__all__ = [
    "FMU_WAITING", "OPPONENTS_ENABLED", "RESET_ATTEMPT", "RESET_FAILED",
    "OpponentControl", "opponent_pose_keys",
]
