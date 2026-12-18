from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
import threading
import time
from typing import Dict, Iterable, List, Optional


@dataclass(frozen=True, slots=True)
class PeerState:
    """Normalized state shared between UAVs across the swarm communication layer."""

    namespace: str
    connected: bool
    armed: bool
    flying: bool
    flight_mode: str
    status: str
    emergency_active: bool
    x: float
    y: float
    z: float
    timestamp: float


def peer_distance_3d(a: PeerState, b: PeerState) -> float:
    return math.sqrt(
        (a.x - b.x) ** 2
        + (a.y - b.y) ** 2
        + (a.z - b.z) ** 2
    )


class CommInterface(ABC):
    """
    Transport-agnostic inter-UAV communication interface.

    Phase 1 uses ROS 2 DDS (DDSCommAdapter). Phase 2 can drop in a
    multi_uav_communication adapter with range limits, packet loss, latency,
    or LoRa/ns-3 without modifying any swarm/RL algorithm.
    """

    @abstractmethod
    def get_peer_state(self, uav_namespace: str) -> Optional[PeerState]:
        pass

    @abstractmethod
    def get_all_peers(self) -> Dict[str, PeerState]:
        pass

    def get_neighbors(
        self,
        uav_namespace: str,
        max_range: Optional[float] = None,
    ) -> List[PeerState]:
        peers = self.get_all_peers()
        origin = peers.get(uav_namespace)
        if origin is None:
            return []

        neighbors: List[PeerState] = []
        for ns, peer in peers.items():
            if ns == uav_namespace:
                continue
            if max_range is not None and peer_distance_3d(origin, peer) > max_range:
                continue
            neighbors.append(peer)
        return neighbors


class InMemoryCommAdapter(CommInterface):
    """Pure Python CommInterface for unit tests and offline MARL/RL training."""

    def __init__(self) -> None:
        self._peers: Dict[str, PeerState] = {}

    def update_peer(self, state: PeerState) -> None:
        self._peers[state.namespace] = state

    def get_peer_state(self, uav_namespace: str) -> Optional[PeerState]:
        return self._peers.get(uav_namespace)

    def get_all_peers(self) -> Dict[str, PeerState]:
        return dict(self._peers)


class DDSCommAdapter(CommInterface):
    """ROS 2 DDS CommInterface subscribing to each UAV's /uavX/uav_state topic."""

    def __init__(self, node, uav_namespaces: Iterable[str]) -> None:
        from multi_uav_interfaces.msg import UAVState

        self._node = node
        self._uav_state_type = UAVState
        self._lock = threading.Lock()
        self._peers: Dict[str, PeerState] = {}
        self._subs: Dict[str, object] = {}

        for ns in uav_namespaces:
            self.ensure_peer(ns)

    def ensure_peer(self, uav_namespace: str) -> None:
        ns = uav_namespace.strip().strip('/')
        if not ns:
            return

        with self._lock:
            if ns in self._subs:
                return

        sub = self._node.create_subscription(
            self._uav_state_type,
            f'/{ns}/uav_state',
            lambda msg, peer_ns=ns: self._on_uav_state(peer_ns, msg),
            10,
        )

        with self._lock:
            self._subs[ns] = sub

    def _on_uav_state(self, peer_ns: str, msg) -> None:
        state = PeerState(
            namespace=peer_ns,
            connected=bool(msg.connected),
            armed=bool(msg.armed),
            flying=bool(msg.flying),
            flight_mode=str(msg.flight_mode),
            status=str(msg.status),
            emergency_active=bool(msg.emergency_active),
            x=float(msg.position.x),
            y=float(msg.position.y),
            z=float(msg.position.z),
            timestamp=time.monotonic(),
        )
        with self._lock:
            self._peers[peer_ns] = state

    def get_peer_state(self, uav_namespace: str) -> Optional[PeerState]:
        ns = uav_namespace.strip().strip('/')
        with self._lock:
            return self._peers.get(ns)

    def get_all_peers(self) -> Dict[str, PeerState]:
        with self._lock:
            return dict(self._peers)
