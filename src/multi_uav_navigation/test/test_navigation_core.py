import math
import pytest

from multi_uav_navigation.coordinate_transformer import (
    CoordinateTransformer,
    GlobalPoint,
)
from multi_uav_navigation.local_navigation import (
    LocalPoint,
    LocalWaypoint,
    euclidean_distance_3d,
    is_within_tolerance,
)
from multi_uav_navigation.waypoint_executor import (
    WaypointExecutionState,
    WaypointExecutor,
)


def test_local_distance_and_tolerance():
    p1 = LocalPoint(0.0, 0.0, 5.0)
    p2 = LocalPoint(3.0, 4.0, 5.0)
    assert math.isclose(euclidean_distance_3d(p1, p2), 5.0, rel_tol=1e-9)
    assert is_within_tolerance(LocalPoint(2.8, 4.0, 5.0), p2, 0.5)
    assert not is_within_tolerance(p1, p2, 0.5)


def test_local_waypoint_validation():
    with pytest.raises(ValueError):
        LocalWaypoint(LocalPoint(0.0, 0.0, 5.0), acceptance_radius=0.0)
    with pytest.raises(ValueError):
        LocalWaypoint(LocalPoint(0.0, 0.0, 5.0), timeout_sec=-1.0)


def test_coordinate_transformer_roundtrip():
    origin = GlobalPoint(latitude=38.7072, longitude=35.5245, relative_altitude=0.0)
    transformer = CoordinateTransformer(origin)

    local_target = LocalPoint(x=120.0, y=-85.0, z=15.0)
    global_pt = transformer.local_to_global(local_target)
    recovered = transformer.global_to_local(global_pt)

    assert math.isclose(recovered.x, local_target.x, abs_tol=1e-6)
    assert math.isclose(recovered.y, local_target.y, abs_tol=1e-6)
    assert math.isclose(recovered.z, local_target.z, abs_tol=1e-6)


def test_coordinate_transformer_requires_origin():
    transformer = CoordinateTransformer()
    with pytest.raises(RuntimeError):
        transformer.global_to_local(GlobalPoint(38.0, 35.0, 10.0))


def test_waypoint_executor_reaches_target_and_times_out():
    executor = WaypointExecutor()
    wp = LocalWaypoint(
        target=LocalPoint(10.0, 0.0, 5.0),
        acceptance_radius=0.5,
        timeout_sec=10.0,
    )

    executor.start(wp, now=100.0)
    eval1 = executor.evaluate(LocalPoint(5.0, 0.0, 5.0), now=102.0)
    assert eval1.state == WaypointExecutionState.ACTIVE
    assert math.isclose(eval1.distance_remaining, 5.0)
    assert math.isclose(eval1.elapsed_time, 2.0)

    eval2 = executor.evaluate(LocalPoint(9.7, 0.0, 5.0), now=104.0)
    assert eval2.state == WaypointExecutionState.REACHED
    assert eval2.distance_remaining <= 0.5

    # Timeout case
    executor.start(wp, now=200.0)
    eval_timeout = executor.evaluate(LocalPoint(2.0, 0.0, 5.0), now=211.0)
    assert eval_timeout.state == WaypointExecutionState.TIMED_OUT
