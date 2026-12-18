from enum import Enum
from typing import Any, Dict, Iterable, List, Tuple

from ..comm_interface import PeerState
from ..swarm_strategy import BaseSwarmAlgorithm, SwarmCommand


class FormationType(Enum):
    V = 'v'
    LINE = 'line'
    COLUMN = 'column'

    @classmethod
    def from_str(cls, raw: str) -> 'FormationType':
        key = raw.strip().lower()
        for member in cls:
            if member.value == key:
                return member
        valid = ', '.join(m.value for m in cls)
        raise ValueError(
            f"Unsupported formation '{raw}'. Valid formations: [{valid}]"
        )


def compute_formation_offset(
    follower_index: int,
    formation: FormationType,
    spacing: float,
) -> Tuple[float, float, float]:
    """
    Compute (dx, dy, dz) offset in local ENU relative to leader position.

    - V formation:
        idx 0 -> (-spacing, +spacing, 0)
        idx 1 -> (-spacing, -spacing, 0)
        idx 2 -> (-2*spacing, +2*spacing, 0)
        idx 3 -> (-2*spacing, -2*spacing, 0)
    - LINE formation (abreast along Y):
        idx 0 -> (0, +spacing, 0), idx 1 -> (0, -spacing, 0), ...
    - COLUMN formation (trail behind along -X):
        idx 0 -> (-spacing, 0, 0), idx 1 -> (-2*spacing, 0, 0), ...
    """
    if spacing <= 0.0:
        raise ValueError('Formation spacing must be positive.')

    rank = (follower_index // 2) + 1
    side = 1.0 if (follower_index % 2 == 0) else -1.0

    if formation == FormationType.V:
        return (-rank * spacing, side * rank * spacing, 0.0)

    if formation == FormationType.LINE:
        return (0.0, side * rank * spacing, 0.0)

    if formation == FormationType.COLUMN:
        return (-(follower_index + 1) * spacing, 0.0, 0.0)

    raise ValueError(f'Unhandled formation: {formation}')


class LeaderFollowerAlgorithm(BaseSwarmAlgorithm):
    """
    Leader-Follower formation controller.

    Followers track the leader's live local ENU position with deterministic
    formation offsets (V, LINE, COLUMN). Safety checks ensure no commands are
    issued if the leader is not airborne or if a follower is in emergency mode.
    """

    def __init__(self) -> None:
        self.leader_namespace: str = 'uav1'
        self.follower_namespaces: List[str] = ['uav2', 'uav3']
        self.formation: FormationType = FormationType.V
        self.spacing: float = 3.0
        self.min_altitude: float = 1.0

    @property
    def name(self) -> str:
        return 'leader_follower'

    def configure(self, **kwargs: Any) -> None:
        if 'leader_namespace' in kwargs and kwargs['leader_namespace']:
            self.leader_namespace = str(kwargs['leader_namespace']).strip().strip('/')

        if 'follower_namespaces' in kwargs and kwargs['follower_namespaces'] is not None:
            followers: Iterable[str] = kwargs['follower_namespaces']
            cleaned = [
                str(ns).strip().strip('/')
                for ns in followers
                if str(ns).strip().strip('/')
            ]
            # Never allow leader to also be commanded as a follower
            self.follower_namespaces = [
                ns for ns in cleaned if ns != self.leader_namespace
            ]

        if 'formation' in kwargs and kwargs['formation']:
            val = kwargs['formation']
            self.formation = (
                val
                if isinstance(val, FormationType)
                else FormationType.from_str(str(val))
            )

        if 'spacing' in kwargs and kwargs['spacing'] is not None:
            spacing_val = float(kwargs['spacing'])
            if spacing_val <= 0.0:
                raise ValueError('spacing must be positive.')
            self.spacing = spacing_val

        if 'min_altitude' in kwargs and kwargs['min_altitude'] is not None:
            min_alt = float(kwargs['min_altitude'])
            if min_alt <= 0.2:
                raise ValueError('min_altitude must be > 0.2m.')
            self.min_altitude = min_alt

    def compute_commands(
        self,
        peers: Dict[str, PeerState],
    ) -> List[SwarmCommand]:
        leader = peers.get(self.leader_namespace)
        if leader is None:
            return []

        if not leader.connected or not leader.flying or leader.emergency_active:
            return []

        commands: List[SwarmCommand] = []
        for idx, follower_ns in enumerate(self.follower_namespaces):
            follower = peers.get(follower_ns)
            if follower is None:
                continue

            if (
                not follower.connected
                or not follower.flying
                or follower.emergency_active
                or follower.flight_mode != 'GUIDED'
            ):
                continue

            dx, dy, dz = compute_formation_offset(
                follower_index=idx,
                formation=self.formation,
                spacing=self.spacing,
            )

            target_z = max(self.min_altitude, leader.z + dz)
            commands.append(
                SwarmCommand(
                    uav_namespace=follower_ns,
                    target_x=leader.x + dx,
                    target_y=leader.y + dy,
                    target_z=target_z,
                )
            )

        return commands
