import math
import unittest
from dataclasses import replace
from simulator import Grid,load_warehouse
from kinematic_sim import Config,execute
from protocol import PeerEpoch,allocate,agreement
from advanced_sim import run_episode,distributed_allocate

class AdvancedTests(unittest.TestCase):
    def test_adaptive_straight(self):
        g=Grid(10,10,frozenset(),.5)
        p=[[(1,1),(2,1),(3,1)]]
        m,_=execute(g,p,[True],[(3,1)],Config(adaptive_slots=True))
        self.assertAlmostEqual(m["makespan_s"],2)
        self.assertEqual(m["completed"],1)
    def test_adaptive_turn(self):
        g=Grid(10,10,frozenset(),.5)
        p=[[(1,1),(1,2)]]
        m,_=execute(g,p,[True],[(1,2)],Config(adaptive_slots=True))
        self.assertAlmostEqual(m["makespan_s"],2)
    def test_allocation(self):
        rows={i:tuple(0 if j==3-i else 9 for j in range(4)) for i in range(4)}
        self.assertEqual(allocate(rows),(0,(3,2,1,0)))
    def test_unreachable_bids(self):
        with self.assertRaises(ValueError):allocate({i:(math.inf,)*4 for i in range(4)})
    def test_epoch_missing_ack(self):
        peers=[PeerEpoch(i) for i in range(4)]
        ok,n,h=agreement(peers,0,{"p":1},drop=(0,1))
        self.assertFalse(ok);self.assertEqual(n,11)
        self.assertFalse(any(p.committed for p in peers))
        self.assertFalse(peers[1].vote(-1,0,h))
        self.assertFalse(peers[1].vote(0,0,"wrong"))
        ok,n,h=agreement(peers,1,{"p":2})
        self.assertTrue(ok);self.assertTrue(all(p.committed for p in peers))
        self.assertFalse(agreement(peers,1,{"p":3})[0])
    def test_episode(self):
        m,tr,manifest=run_episode(load_warehouse(),43)
        self.assertEqual(m["conflict_pairs_upper_bound"],0)
        self.assertLessEqual(m["adaptive_makespan_s"],m["fixed_makespan_s"])
        self.assertEqual(len(manifest["robots"]),4)
        self.assertTrue(m["event"])
        self.assertTrue(m["completed"]==4 or m["blocked"])
    def test_dropped_ack_stops(self):
        m,tr,_=run_episode(load_warehouse(),43,drop=True)
        self.assertTrue(m["event"]);self.assertTrue(m["blocked"])
        self.assertAlmostEqual(m["makespan_s"],tr["event"]["t_s"])
        self.assertEqual(m["conflict_pairs_upper_bound"],0)
