from dataclasses import dataclass

from numpy import float64
from numpy.typing import NDArray


@dataclass(frozen=True, eq=False)
class TrackData:
    """Static track geometry and optional references in SI units."""

    x: NDArray[float64]
    y: NDArray[float64]
    x_left: NDArray[float64]
    y_left: NDArray[float64]
    x_right: NDArray[float64]
    y_right: NDArray[float64]
    name: str | None = None
    yaw: NDArray[float64] | None = None
    s: NDArray[float64] | None = None
    ds: float | None = None
    v_ref: NDArray[float64] | None = None
    hard_left: tuple[NDArray[float64], NDArray[float64]] | None = None
    hard_right: tuple[NDArray[float64], NDArray[float64]] | None = None
