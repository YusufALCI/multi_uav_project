from abc import ABC, abstractmethod
from typing import Callable, Optional

from .operation_result import OperationResult

CompletionCallback = Callable[[OperationResult], None]


class ControlBackend(ABC):
    """Asynchronous interface for UAV autopilot operations."""

    @abstractmethod
    def arm(self, on_complete: CompletionCallback) -> bool:
        pass

    @abstractmethod
    def disarm(self, on_complete: CompletionCallback) -> bool:
        pass

    @abstractmethod
    def takeoff(
        self,
        altitude: float,
        on_complete: CompletionCallback
    ) -> bool:
        pass

    @abstractmethod
    def land(self, on_complete: CompletionCallback) -> bool:
        pass

    @abstractmethod
    def set_mode(
        self,
        mode: str,
        on_complete: CompletionCallback
    ) -> bool:
        pass

    @abstractmethod
    def send_position_setpoint(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float] = None,
        frame_id: str = 'map'
    ) -> bool:
        """Send a local ENU position setpoint to the autopilot."""
        pass

    def configure_stream_rate(self, rate_hz: int = 10) -> bool:
        """Optionally configure telemetry stream rate after FCU connects."""
        return True
