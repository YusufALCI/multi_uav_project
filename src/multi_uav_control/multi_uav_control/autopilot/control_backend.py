from abc import ABC, abstractmethod
from typing import Callable

from .operation_result import OperationResult
from rclpy.task import Future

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