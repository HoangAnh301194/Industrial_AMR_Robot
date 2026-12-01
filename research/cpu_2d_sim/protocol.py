"""Deterministic four-peer allocation and epoch agreement model.
Reliable in-process transport only; no Byzantine or asynchronous consensus claim.
"""
from dataclasses import dataclass, field
from hashlib import sha256
from itertools import permutations
import json
import math

IDS=(0,1,2,3)

def digest(value):
    return sha256(json.dumps(value,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()

def allocate(rows):
    """Each peer independently solves the same four-by-four bid matrix."""
    if set(rows)!=set(IDS) or any(len(rows[i])!=4 for i in IDS):
        raise ValueError("four complete bid rows required")
    options=[]
    for p in permutations(IDS):
        cost=sum(rows[i][p[i]] for i in IDS)
        if math.isfinite(cost):
            options.append((cost,p))
    if not options:
        raise ValueError("no feasible one-to-one assignment")
    return min(options)

@dataclass
class PeerEpoch:
    id: int
    epoch: int = -1
    proposal: str = ""
    votes: dict = field(default_factory=dict)
    committed: bool = False

    def prepare(self,epoch,proposal):
        if epoch<=self.epoch:
            return False
        self.epoch=epoch; self.proposal=proposal; self.votes={self.id:proposal}; self.committed=False
        return True

    def vote(self,epoch,sender,proposal):
        if epoch!=self.epoch or sender not in IDS or proposal!=self.proposal:
            return False
        self.votes[sender]=proposal
        return True

    def commit(self):
        self.committed=set(self.votes)==set(IDS) and all(v==self.proposal for v in self.votes.values())
        return self.committed

def agreement(peers,epoch,payload,drop=None):
    """Simulated barrier: all peers must acknowledge the same epoch/digest."""
    if sorted(p.id for p in peers)!=list(IDS):
        raise ValueError("four distinct peers required")
    h=digest(payload)
    if any(epoch<=p.epoch for p in peers):
        return False,0,h
    for p in peers:
        p.prepare(epoch,h)
    count=0
    for sender in peers:
        for receiver in peers:
            if sender.id!=receiver.id and (sender.id,receiver.id)!=drop:
                receiver.vote(epoch,sender.id,h);count+=1
    # Global harness checks readiness before releasing a single execution barrier.
    ready=all(set(p.votes)==set(IDS) for p in peers)
    if ready:
        for p in peers: p.commit()
    return ready,count,h
