"""Emulated peer-to-peer token reservation; no ROS or network dependencies.

Each agent owns its path and maintains its own peer reservation cache.
The in-process harness delivers reliable broadcasts and passes the token in ID order.
This is a decentralized-planning baseline, not a fully autonomous swarm protocol.
"""
from dataclasses import dataclass, field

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

def peer_plan(grid, starts, goals, planner, separation, horizon):
    """All peers publish initial positions, then plan locally on token receipt.
    A failed peer stays parked. Peers execute their agreed paths simultaneously.
    No central route computation or task allocation; shared map, ideal messaging
    and synchronized clock assumed. The harness is only a simulated transport.
    """
    peers = [Peer(i,s,g) for i,(s,g) in enumerate(zip(starts,goals))]
    messages = 0
    def broadcast(agent):
        nonlocal messages
        for receiver in peers:
            if receiver.id != agent.id:
                receiver.receive(agent.id,agent.path)
                messages += 1
    for agent in peers:
        broadcast(agent)
    for agent in peers:
        agent.reserve(grid,planner,separation,horizon)
        broadcast(agent)
    return [list(p.path) for p in peers], [p.success for p in peers], messages
