"""Emulated peer-to-peer token reservation; no ROS or network dependencies.

Each agent owns its path and maintains its own peer reservation cache.
The in-process harness delivers reliable broadcasts and passes the token in ID order.
This is a decentralized-planning baseline, not a fully autonomous swarm protocol.
"""
from dataclasses import dataclass, field
from itertools import permutations

@dataclass
class Peer:
    id: int
    start: tuple
    goal: tuple
    path: tuple = field(init=False)
    received: dict = field(default_factory=dict)
    success: bool = False

    def __post_init__(self):
        self.path = (self.start,)

    def receive(self, sender, path):
        if sender != self.id:
            self.received[sender] = tuple(path)

    def reserve(self, grid, planner, separation, horizon):
        other_paths = [self.received[i] for i in sorted(self.received)]
        path = planner(grid, self.start, self.goal, other_paths, separation, horizon)
        self.success = path is not None
        self.path = tuple(path) if self.success else (self.start,)

def peer_plan(grid, starts, goals, planner, separation, horizon, order=None):
    """All peers publish initial positions, then plan locally on token receipt.
    A failed peer stays parked. Peers execute their agreed paths simultaneously.
    No central route computation or task allocation; shared map, ideal messaging
    and synchronized clock assumed. The harness is only a simulated transport.
    """
    peers = [Peer(i,s,g) for i,(s,g) in enumerate(zip(starts,goals))]
    order = tuple(range(len(peers))) if order is None else tuple(order)
    if sorted(order) != list(range(len(peers))):
        raise ValueError('order must be a permutation of peer IDs')
    messages = 0
    def broadcast(agent):
        nonlocal messages
        for receiver in peers:
            if receiver.id != agent.id:
                receiver.receive(agent.id,agent.path)
                messages += 1
    for agent in peers:
        broadcast(agent)
    for i in order:
        agent = peers[i]
        agent.reserve(grid,planner,separation,horizon)
        broadcast(agent)
    return [list(p.path) for p in peers], [p.success for p in peers], messages

def adaptive_peer_plan(grid, starts, goals, planner, separation, horizon, max_rounds=24):
    """Pre-execution priority retry for exactly four peers.

    A round is a fresh token negotiation from the original stationary poses.
    No robot executes a candidate until negotiation finishes. Try failed peers
    first, then remaining permutations, without duplicate orders. Stop at the
    first complete solution, otherwise retain the safest best partial plan
    (all candidates inherit swept clearance from the reservation planner).
    This is not runtime deadlock recovery or a complete MAPF solver.
    """
    if len(starts) != 4 or len(goals) != 4:
        raise ValueError("adaptive_peer requires exactly four robots")
    if not 1 <= max_rounds <= 24:
        raise ValueError("max_rounds must be in 1..24")
    ids=tuple(range(4))
    remaining=list(permutations(ids))
    order=ids
    best=None
    history=[]
    messages=0
    while remaining and len(history)<max_rounds:
        remaining.remove(order)
        paths,success,count=peer_plan(grid,starts,goals,planner,separation,horizon,order)
        messages+=count
        # Lexicographic: maximize completed; prefer shorter makespan then sum of times.
        cost=(-sum(success),max(len(p)-1 for p in paths),sum(len(p)-1 for p in paths))
        history.append(dict(order=list(order),completed=sum(success),cost=list(cost)))
        if best is None or cost<best[0]:
            best=(cost,paths,success,order)
        if all(success) or not remaining:
            break
        # Failed peers get precedence in the next untried permutation.
        failed=[i for i in ids if not success[i]]
        order=min(remaining,key=lambda p:(sum(p.index(i) for i in failed),p))
    _,paths,success,selected=best
    return paths,success,dict(priority_rounds=len(history),peer_messages=messages,
                              selected_order=list(selected),negotiation=history)
