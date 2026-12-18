from dataclasses import dataclass
import math


@dataclass(frozen=True, slots=True)
class LocalPoint:
    """3D point in local ENU coordinates (meters): x=East, y=North, z=Up."""

    x: float
    y: float
    z: float


@dataclass(frozen=True, slots=True)
class LocalWaypoint:
    """Validated local ENU waypoint target."""

    target: LocalPoint
    acceptance_radius: float = 0.5
    timeout_sec: float = 60.0

    def __post_init__(self) -> None:
        if self.acceptance_radius <= 0.0:
            raise ValueError('acceptance_radius must be positive.')

        if self.timeout_sec <= 0.0:
            raise ValueError('timeout_sec must be positive.')


def euclidean_distance_3d(a: LocalPoint, b: LocalPoint) -> float:
    """Return 3D Euclidean distance between two local ENU points in meters."""
    return math.sqrt(
        (a.x - b.x) ** 2
        + (a.y - b.y) ** 2
        + (a.z - b.z) ** 2
    )


def is_within_tolerance(
    current: LocalPoint,
    target: LocalPoint,
    acceptance_radius: float
) -> bool:
    """Return True when current position is within acceptance_radius of target."""
    if acceptance_radius <= 0.0:
        raise ValueError('acceptance_radius must be positive.')

    return euclidean_distance_3d(current, target) <= acceptance_radius
