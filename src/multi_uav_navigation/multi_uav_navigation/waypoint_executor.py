from dataclasses import dataclass
from enum import Enum, auto
import time
from typing import Optional

from .local_navigation import LocalPoint, LocalWaypoint, euclidean_distance_3d


class WaypointExecutionState(Enum):
    IDLE = auto()
    ACTIVE = auto()
    REACHED = auto()
    TIMED_OUT = auto()
    CANCELLED = auto()
    ABORTED = auto()


@dataclass(frozen=True, slots=True)
class WaypointStepEvaluation:
    state: WaypointExecutionState
    distance_remaining: float
    elapsed_time: float


class WaypointExecutor:
    """
    Pure, ROS-independent state evaluator for single waypoint execution.

    Tracks the active local waypoint, distance to target, acceptance radius,
    and timeout deadline.
    """

    def __init__(self) -> None:
        self._waypoint: Optional[LocalWaypoint] = None
        self._start_time: Optional[float] = None
        self._state: WaypointExecutionState = WaypointExecutionState.IDLE
        self._last_distance: float = float('inf')

    @property
    def waypoint(self) -> Optional[LocalWaypoint]:
        return self._waypoint

    @property
    def state(self) -> WaypointExecutionState:
        return self._state

    @property
    def last_distance(self) -> float:
        return self._last_distance

    def start(
        self,
        waypoint: LocalWaypoint,
        now: Optional[float] = None
    ) -> None:
        self._waypoint = waypoint
        self._start_time = time.monotonic() if now is None else float(now)
        self._state = WaypointExecutionState.ACTIVE
        self._last_distance = float('inf')

    def evaluate(
        self,
        current_position: LocalPoint,
        now: Optional[float] = None
    ) -> WaypointStepEvaluation:
        if self._waypoint is None or self._start_time is None:
            raise RuntimeError('WaypointExecutor has no active waypoint.')

        current_time = time.monotonic() if now is None else float(now)
        elapsed = max(0.0, current_time - self._start_time)
        distance = euclidean_distance_3d(current_position, self._waypoint.target)
        self._last_distance = distance

        if distance <= self._waypoint.acceptance_radius:
            self._state = WaypointExecutionState.REACHED
        elif elapsed >= self._waypoint.timeout_sec:
            self._state = WaypointExecutionState.TIMED_OUT
        else:
            self._state = WaypointExecutionState.ACTIVE

        return WaypointStepEvaluation(
            state=self._state,
            distance_remaining=distance,
            elapsed_time=elapsed,
        )

    def mark_cancelled(self) -> None:
        self._state = WaypointExecutionState.CANCELLED

    def mark_aborted(self) -> None:
        self._state = WaypointExecutionState.ABORTED

    def reset(self) -> None:
        self._waypoint = None
        self._start_time = None
        self._state = WaypointExecutionState.IDLE
        self._last_distance = float('inf')
