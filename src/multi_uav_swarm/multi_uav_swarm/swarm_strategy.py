from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Type

from .comm_interface import PeerState


@dataclass(frozen=True, slots=True)
class SwarmCommand:
    """
    High-level local ENU position command emitted by a swarm algorithm.

    Algorithms emit SwarmCommands rather than touching MAVROS directly.
    SwarmNode forwards these to /uavX/control/position_setpoint so
    multi_uav_control enforces emergency RTL/LAND priority.
    """

    uav_namespace: str
    target_x: float
    target_y: float
    target_z: float
    yaw: Optional[float] = None


class BaseSwarmAlgorithm(ABC):
    """
    Plugin-friendly contract for all swarm algorithms (Leader-Follower, ABC,
    MARL/MAPPO policies, consensus, etc.).

    Implementations stay ROS-independent so the exact same algorithm class can
    be evaluated offline in Python/RL training and deployed live in SwarmNode.
    """

    @property
    @abstractmethod
    def name(self) -> str:
        pass

    @abstractmethod
    def configure(self, **kwargs: Any) -> None:
        pass

    @abstractmethod
    def compute_commands(
        self,
        peers: Dict[str, PeerState],
    ) -> List[SwarmCommand]:
        pass


class SwarmAlgorithmRegistry:
    """Factory registry for pluggable swarm algorithms."""

    def __init__(self) -> None:
        self._algorithms: Dict[str, Type[BaseSwarmAlgorithm]] = {}

    def register(
        self,
        name: str,
        algorithm_cls: Type[BaseSwarmAlgorithm],
    ) -> None:
        key = name.strip().lower()
        if not key:
            raise ValueError('Algorithm name cannot be empty.')
        self._algorithms[key] = algorithm_cls

    def create(self, name: str, **kwargs: Any) -> BaseSwarmAlgorithm:
        key = name.strip().lower()
        if key not in self._algorithms:
            available = ', '.join(sorted(self._algorithms.keys()))
            raise ValueError(
                f"Unknown swarm algorithm '{name}'. Available: [{available}]"
            )
        instance = self._algorithms[key]()
        if kwargs:
            instance.configure(**kwargs)
        return instance

    def list_algorithms(self) -> List[str]:
        return sorted(self._algorithms.keys())
