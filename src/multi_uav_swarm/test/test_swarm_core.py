import math
import pytest

from multi_uav_swarm.algorithms.leader_follower import (
    FormationType,
    LeaderFollowerAlgorithm,
    compute_formation_offset,
)
from multi_uav_swarm.comm_interface import InMemoryCommAdapter, PeerState
from multi_uav_swarm.swarm_strategy import SwarmAlgorithmRegistry


def _make_peer(
    ns: str,
    x: float,
    y: float,
    z: float,
    flying: bool = True,
    mode: str = 'GUIDED',
    emergency: bool = False,
    connected: bool = True,
) -> PeerState:
    return PeerState(
        namespace=ns,
        connected=connected,
        armed=flying,
        flying=flying,
        flight_mode=mode,
        status='FLYING' if flying else 'STANDBY',
        emergency_active=emergency,
        x=x,
        y=y,
        z=z,
        timestamp=1.0,
    )


def test_formation_offsets_v_line_column():
    assert compute_formation_offset(0, FormationType.V, 3.0) == (-3.0, 3.0, 0.0)
    assert compute_formation_offset(1, FormationType.V, 3.0) == (-3.0, -3.0, 0.0)
    assert compute_formation_offset(2, FormationType.V, 3.0) == (-6.0, 6.0, 0.0)
    assert compute_formation_offset(0, FormationType.LINE, 4.0) == (0.0, 4.0, 0.0)
    assert compute_formation_offset(1, FormationType.LINE, 4.0) == (0.0, -4.0, 0.0)
    assert compute_formation_offset(0, FormationType.COLUMN, 3.0) == (-3.0, 0.0, 0.0)
    assert compute_formation_offset(1, FormationType.COLUMN, 3.0) == (-6.0, 0.0, 0.0)


def test_leader_follower_v_formation_and_emergency_exclusion():
    comm = InMemoryCommAdapter()
    comm.update_peer(_make_peer('uav1', 10.0, 5.0, 6.0))
    comm.update_peer(_make_peer('uav2', 0.0, 3.0, 5.0))
    comm.update_peer(_make_peer('uav3', 0.0, 6.0, 5.0, emergency=True))

    algo = LeaderFollowerAlgorithm()
    algo.configure(
        leader_namespace='uav1',
        follower_namespaces=['uav2', 'uav3'],
        formation='v',
        spacing=3.0,
    )

    cmds = algo.compute_commands(comm.get_all_peers())
    # uav3 is in emergency -> excluded; uav2 gets (-3, +3, 0) relative to leader
    assert len(cmds) == 1
    assert cmds[0].uav_namespace == 'uav2'
    assert math.isclose(cmds[0].target_x, 7.0)
    assert math.isclose(cmds[0].target_y, 8.0)
    assert math.isclose(cmds[0].target_z, 6.0)


def test_leader_follower_no_commands_when_leader_not_flying():
    comm = InMemoryCommAdapter()
    comm.update_peer(_make_peer('uav1', 0.0, 0.0, 0.2, flying=False))
    comm.update_peer(_make_peer('uav2', 0.0, 3.0, 5.0, flying=True))

    algo = LeaderFollowerAlgorithm()
    algo.configure(leader_namespace='uav1', follower_namespaces=['uav2'])
    assert algo.compute_commands(comm.get_all_peers()) == []


def test_comm_interface_neighbor_range_filter():
    comm = InMemoryCommAdapter()
    comm.update_peer(_make_peer('uav1', 0.0, 0.0, 5.0))
    comm.update_peer(_make_peer('uav2', 3.0, 4.0, 5.0))   # 5m away
    comm.update_peer(_make_peer('uav3', 30.0, 0.0, 5.0))  # 30m away

    near = comm.get_neighbors('uav1', max_range=10.0)
    assert [p.namespace for p in near] == ['uav2']
    all_neighbors = comm.get_neighbors('uav1')
    assert len(all_neighbors) == 2


def test_algorithm_registry_creates_and_rejects_unknown():
    registry = SwarmAlgorithmRegistry()
    registry.register('leader_follower', LeaderFollowerAlgorithm)
    assert registry.list_algorithms() == ['leader_follower']

    algo = registry.create('leader_follower', formation='line', spacing=4.0)
    assert algo.name == 'leader_follower'

    with pytest.raises(ValueError):
        registry.create('unknown_algo')
