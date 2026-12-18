from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Tuple


class MissionLifecycleState(Enum):
    CREATED = auto()
    READY = auto()
    RUNNING = auto()
    COMPLETED = auto()
    FAILED = auto()
    CANCELLED = auto()


class MissionType(Enum):
    WAYPOINT_LIST = 0
    GRID_SEARCH = 1
    PATROL = 2


@dataclass(frozen=True, slots=True)
class WaypointSpec:
    """Local ENU waypoint coordinates in meters."""

    x: float
    y: float
    z: float


@dataclass(frozen=True, slots=True)
class MissionConfig:
    """Validated specification for a single UAV mission."""

    mission_id: str
    uav_namespace: str
    mission_type: MissionType
    waypoints: Tuple[WaypointSpec, ...] = field(default_factory=tuple)
    acceptance_radius: float = 0.5
    waypoint_timeout_sec: float = 60.0
    auto_takeoff: bool = False
    land_on_complete: bool = False

    def __post_init__(self) -> None:
        if not self.mission_id.strip():
            raise ValueError('mission_id cannot be empty.')
        if not self.uav_namespace.strip():
            raise ValueError('uav_namespace cannot be empty.')
        if self.acceptance_radius <= 0.0:
            raise ValueError('acceptance_radius must be positive.')
        if self.waypoint_timeout_sec <= 0.0:
            raise ValueError('waypoint_timeout_sec must be positive.')


@dataclass(frozen=True, slots=True)
class MissionProgress:
    """Snapshot of current mission execution status."""

    mission_id: str
    uav_namespace: str
    mission_type: MissionType
    state: MissionLifecycleState
    current_waypoint_index: int
    completed_waypoints: int
    total_waypoints: int
    progress_percent: float
    message: str


class BaseMission(ABC):
    """
    Plugin-friendly abstract contract for all MultiUAV missions.

    Future SearchMission, TrackingMission, or ObstacleAvoidanceMission classes
    implement this contract without changing MissionManager or navigation code.
    """

    def __init__(self, config: MissionConfig) -> None:
        self.config = config
        self._state = MissionLifecycleState.CREATED
        self._message = 'Mission created.'

    @property
    def state(self) -> MissionLifecycleState:
        return self._state

    @abstractmethod
    def initialize(self) -> None:
        """Prepare mission plan and transition CREATED -> READY."""
        pass

    @abstractmethod
    def start(self) -> None:
        """Start mission execution and transition READY -> RUNNING."""
        pass

    @abstractmethod
    def cancel(self, reason: str = 'Mission cancelled.') -> None:
        """Cancel mission execution and transition to CANCELLED."""
        pass

    @abstractmethod
    def fail(self, reason: str) -> None:
        """Mark mission as FAILED with a descriptive reason."""
        pass

    @abstractmethod
    def get_status(self) -> MissionProgress:
        """Return a snapshot of current mission progress."""
        pass
