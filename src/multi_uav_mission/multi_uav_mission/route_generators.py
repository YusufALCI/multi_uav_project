import math
from typing import Iterable, Tuple

from .base_mission import WaypointSpec


def validate_waypoints(waypoints: Iterable[WaypointSpec]) -> Tuple[WaypointSpec, ...]:
    """Validate and freeze a non-empty sequence of local ENU waypoints."""
    result = tuple(waypoints)

    if not result:
        raise ValueError('Mission requires at least one waypoint.')

    for index, wp in enumerate(result):
        if not (math.isfinite(wp.x) and math.isfinite(wp.y) and math.isfinite(wp.z)):
            raise ValueError(f'Waypoint #{index} contains non-finite coordinates.')
        if wp.z <= 0.2:
            raise ValueError(
                f'Waypoint #{index} altitude z={wp.z}m must be > 0.2m for safe flight.'
            )

    return result


def generate_grid_search_route(
    origin_x: float,
    origin_y: float,
    width: float,
    height: float,
    altitude: float,
    lane_spacing: float = 4.0,
) -> Tuple[WaypointSpec, ...]:
    """
    Generate a boustrophedon (lawnmower) Search & Rescue grid route in local ENU.

    Sweeps along X (East) in parallel lanes spaced along Y (North) from
    [origin_y, origin_y + height].
    """
    if width <= 0.0 or height <= 0.0:
        raise ValueError('Grid search area width and height must be positive.')
    if lane_spacing <= 0.0:
        raise ValueError('Grid search lane_spacing must be positive.')
    if altitude <= 0.2:
        raise ValueError('Grid search cruise altitude must be > 0.2m.')

    lane_count = max(1, int(math.ceil(height / lane_spacing)))
    y_positions = [
        min(origin_y + i * lane_spacing, origin_y + height)
        for i in range(lane_count + 1)
    ]

    # Deduplicate last lane if exact multiple produced a duplicate within epsilon
    deduped_y = []
    for y_val in y_positions:
        if not deduped_y or abs(y_val - deduped_y[-1]) > 1e-6:
            deduped_y.append(y_val)

    waypoints = []
    for lane_idx, y_val in enumerate(deduped_y):
        if lane_idx % 2 == 0:
            waypoints.append(WaypointSpec(x=origin_x, y=y_val, z=altitude))
            waypoints.append(WaypointSpec(x=origin_x + width, y=y_val, z=altitude))
        else:
            waypoints.append(WaypointSpec(x=origin_x + width, y=y_val, z=altitude))
            waypoints.append(WaypointSpec(x=origin_x, y=y_val, z=altitude))

    return validate_waypoints(waypoints)


def generate_patrol_route(
    origin_x: float,
    origin_y: float,
    width: float,
    height: float,
    altitude: float,
) -> Tuple[WaypointSpec, ...]:
    """
    Generate a closed rectangular reconnaissance / patrol route in local ENU.
    """
    if width <= 0.0 or height <= 0.0:
        raise ValueError('Patrol area width and height must be positive.')
    if altitude <= 0.2:
        raise ValueError('Patrol cruise altitude must be > 0.2m.')

    waypoints = (
        WaypointSpec(x=origin_x, y=origin_y, z=altitude),
        WaypointSpec(x=origin_x + width, y=origin_y, z=altitude),
        WaypointSpec(x=origin_x + width, y=origin_y + height, z=altitude),
        WaypointSpec(x=origin_x, y=origin_y + height, z=altitude),
        WaypointSpec(x=origin_x, y=origin_y, z=altitude),
    )

    return validate_waypoints(waypoints)
