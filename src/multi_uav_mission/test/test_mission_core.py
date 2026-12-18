import math
import pytest

from multi_uav_mission.base_mission import (
    MissionConfig,
    MissionLifecycleState,
    MissionType,
    WaypointSpec,
)
from multi_uav_mission.navigation_mission import NavigationMission
from multi_uav_mission.route_generators import (
    generate_grid_search_route,
    generate_patrol_route,
    validate_waypoints,
)


def test_validate_waypoints_rejects_empty_and_unsafe_altitude():
    with pytest.raises(ValueError):
        validate_waypoints([])
    with pytest.raises(ValueError):
        validate_waypoints([WaypointSpec(0.0, 0.0, 0.1)])
    with pytest.raises(ValueError):
        validate_waypoints([WaypointSpec(float('nan'), 0.0, 5.0)])


def test_grid_search_route_boustrophedon_order():
    route = generate_grid_search_route(
        origin_x=0.0,
        origin_y=0.0,
        width=10.0,
        height=8.0,
        altitude=6.0,
        lane_spacing=4.0,
    )
    # 3 lanes at y=0, y=4, y=8 -> 6 waypoints alternating direction
    assert len(route) == 6
    assert route[0] == WaypointSpec(0.0, 0.0, 6.0)
    assert route[1] == WaypointSpec(10.0, 0.0, 6.0)
    assert route[2] == WaypointSpec(10.0, 4.0, 6.0)
    assert route[3] == WaypointSpec(0.0, 4.0, 6.0)
    assert route[4] == WaypointSpec(0.0, 8.0, 6.0)
    assert route[5] == WaypointSpec(10.0, 8.0, 6.0)


def test_patrol_route_closes_loop():
    route = generate_patrol_route(
        origin_x=2.0,
        origin_y=3.0,
        width=10.0,
        height=5.0,
        altitude=7.0,
    )
    assert len(route) == 5
    assert route[0] == WaypointSpec(2.0, 3.0, 7.0)
    assert route[-1] == route[0]
    assert route[2] == WaypointSpec(12.0, 8.0, 7.0)


def test_navigation_mission_full_lifecycle():
    waypoints = (
        WaypointSpec(5.0, 0.0, 5.0),
        WaypointSpec(5.0, 5.0, 5.0),
        WaypointSpec(0.0, 5.0, 5.0),
    )
    config = MissionConfig(
        mission_id='test_m1',
        uav_namespace='uav1',
        mission_type=MissionType.WAYPOINT_LIST,
        waypoints=waypoints,
    )
    mission = NavigationMission(config)
    assert mission.state == MissionLifecycleState.CREATED

    mission.initialize()
    assert mission.state == MissionLifecycleState.READY
    assert mission.get_status().total_waypoints == 3

    mission.start()
    assert mission.state == MissionLifecycleState.RUNNING
    assert mission.current_waypoint == waypoints[0]
    assert math.isclose(mission.get_status().progress_percent, 0.0)

    next_wp = mission.advance_waypoint()
    assert next_wp == waypoints[1]
    assert mission.get_status().completed_waypoints == 1

    next_wp = mission.advance_waypoint()
    assert next_wp == waypoints[2]
    assert mission.get_status().completed_waypoints == 2

    next_wp = mission.advance_waypoint()
    assert next_wp is None
    assert mission.state == MissionLifecycleState.COMPLETED
    assert math.isclose(mission.get_status().progress_percent, 100.0)


def test_navigation_mission_cancel_and_fail():
    config = MissionConfig(
        mission_id='test_cancel',
        uav_namespace='uav2',
        mission_type=MissionType.PATROL,
        waypoints=generate_patrol_route(0.0, 0.0, 10.0, 10.0, 5.0),
    )
    mission = NavigationMission(config)
    mission.initialize()
    mission.start()
    mission.advance_waypoint()
    mission.cancel('Operator cancelled.')
    status = mission.get_status()
    assert status.state == MissionLifecycleState.CANCELLED
    assert status.completed_waypoints == 1
    assert 'cancelled' in status.message.lower()

    mission2 = NavigationMission(config)
    mission2.initialize()
    mission2.start()
    mission2.fail('Emergency RTL active.')
    assert mission2.state == MissionLifecycleState.FAILED
