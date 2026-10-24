from abc import ABC, abstractmethod


class ControlBackend(ABC):

    @abstractmethod
    def arm(self) -> bool:
        pass

    @abstractmethod
    def disarm(self) -> bool:
        pass

    @abstractmethod
    def takeoff(self, altitude: float) -> bool:
        pass

    @abstractmethod
    def land(self) -> bool:
        pass

    @abstractmethod
    def set_mode(self, mode: str) -> bool:
        pass