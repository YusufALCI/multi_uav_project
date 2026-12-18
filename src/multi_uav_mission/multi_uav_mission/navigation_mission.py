from typing import Optional, Tuple

from .base_mission import (
    BaseMission,
    MissionConfig,
    MissionLifecycleState,
    MissionProgress,
    WaypointSpec,
)
from .route_generators import validate_waypoints


class NavigationMission(BaseMission):
    """
    Executes an ordered sequence of local ENU waypoints.

    Pure mission state tracker (ROS-independent) so MissionManager handles
    ROS Action transport while NavigationMission owns mission progression rules.
    """

    def __init__(self, config: MissionConfig) -> None:
        super().__init__(config)
        self._waypoints: Tuple[WaypointSpec, ...] = ()
        self._current_index: int = 0
        self._completed_count: int = 0

    @property
    def waypoints(self) -> Tuple[WaypointSpec, ...]:
        return self._waypoints

    @property
    def current_waypoint(self) -> Optional[WaypointSpec]:
        if 0 <= self._current_index < len(self._waypoints):
            return self._waypoints[self._current_index]
        return None

    def initialize(self) -> None:
        if self._state != MissionLifecycleState.CREATED:
            raise RuntimeError(
                f'Cannot initialize mission from state {self._state.name}.'
            )

        self._waypoints = validate_waypoints(self.config.waypoints)
        self._current_index = 0
        self._completed_count = 0
        self._state = MissionLifecycleState.READY
        self._message = (
            f'Mission initialized with {len(self._waypoints)} waypoint(s).'
        )

    def start(self) -> None:
        if self._state != MissionLifecycleState.READY:
            raise RuntimeError(
                f'Cannot start mission from state {self._state.name}.'
            )

        self._state = MissionLifecycleState.RUNNING
        self._message = (
            f'Navigating to waypoint 1/{len(self._waypoints)}.'
        )

    def advance_waypoint(self) -> Optional[WaypointSpec]:
        """
        Mark the current waypoint completed and return the next waypoint,
        or None if the mission is now COMPLETED.
        """
        if self._state != MissionLifecycleState.RUNNING:
            raise RuntimeError(
                f'Cannot advance waypoint from state {self._state.name}.'
            )

        self._completed_count += 1
        self._current_index += 1

        if self._completed_count >= len(self._waypoints):
            self._state = MissionLifecycleState.COMPLETED
            self._message = (
                f'All {len(self._waypoints)} waypoint(s) completed.'
            )
            return None

        self._message = (
            f'Navigating to waypoint '
            f'{self._current_index + 1}/{len(self._waypoints)}.'
        )
        return self._waypoints[self._current_index]

    def cancel(self, reason: str = 'Mission cancelled.') -> None:
        if self._state in (
            MissionLifecycleState.COMPLETED,
            MissionLifecycleState.FAILED,
            MissionLifecycleState.CANCELLED,
        ):
            return
        self._state = MissionLifecycleState.CANCELLED
        self._message = reason

    def fail(self, reason: str) -> None:
        if self._state in (
            MissionLifecycleState.COMPLETED,
            MissionLifecycleState.CANCELLED,
        ):
            return
        self._state = MissionLifecycleState.FAILED
        self._message = reason

    def get_status(self) -> MissionProgress:
        total = len(self._waypoints)
        progress = (
            (100.0 * self._completed_count / total)
            if total > 0
            else 0.0
        )
        active_idx = (
            min(self._current_index, total - 1)
            if total > 0
            else 0
        )

        return MissionProgress(
            mission_id=self.config.mission_id,
            uav_namespace=self.config.uav_namespace,
            mission_type=self.config.mission_type,
            state=self._state,
            current_waypoint_index=active_idx,
            completed_waypoints=self._completed_count,
            total_waypoints=total,
            progress_percent=progress,
            message=self._message,
        )
