import unittest
from simulator import Grid, load_warehouse, astar, space_time_astar, swept_distance2, plan, metrics, scenario, run

class TestSimulator(unittest.TestCase):
    def test_map(self):
        g=load_warehouse()
        self.assertEqual((g.width,g.height),(32,20))
        self.assertTrue(g.blocked)
        self.assertTrue(g.free((16,10)))
        self.assertFalse(g.free((0,0)))
    def test_astar(self):
        g=Grid(5,5,frozenset({(2,2)}),1.)
        path=astar(g,(0,2),(4,2))
        self.assertEqual(len(path),7)
        self.assertNotIn((2,2),path)
    def test_swept_swap(self):
        self.assertEqual(swept_distance2((0,0),(1,0),(1,0),(0,0)),0)
    def test_swept_parallel(self):
        self.assertEqual(swept_distance2((0,0),(1,0),(0,2),(1,2)),4)
    def test_crossing_wait_or_detour(self):
        g=Grid(7,7,frozenset(),1.)
        starts=[(0,3),(3,0)]; goals=[(6,3),(3,6)]
        p,s,t=plan(g,starts,goals,"independent",1.)
        self.assertGreater(metrics(g,p,s,t,1.)["conflict_pairs"],0)
        p,s,t=plan(g,starts,goals,"reservation",1.)
        m=metrics(g,p,s,t,1.)
        self.assertEqual(m["completed"],2)
        self.assertEqual(m["conflict_pairs"],0)
    def test_terminal_reservation(self):
        g=Grid(5,5,frozenset(),1.)
        self.assertIsNone(space_time_astar(g,(0,0),(2,2),[[(4,2),(3,2),(2,2)]],1.))
    def test_goal_future_passage(self):
        g=Grid(5,5,frozenset(),1.)
        other=[(4,0),(4,1),(4,2),(3,2),(2,2),(1,2),(0,2)]
        p=space_time_astar(g,(2,1),(2,2),[other],1.)
        self.assertIsNotNone(p)
        self.assertGreaterEqual(len(p)-1,5)
        self.assertEqual(metrics(g,[p,other],[True,True],0,1.)["conflict_pairs"],0)
    def test_unreachable_and_budget(self):
        g=Grid(5,5,frozenset({(2,y) for y in range(5)}),1.)
        self.assertIsNone(astar(g,(0,0),(4,4)))
        self.assertIsNone(space_time_astar(g,(0,0),(4,4),[],1.,10))
    def test_seed(self):
        g=load_warehouse()
        self.assertEqual(scenario(g,5,42),scenario(g,5,42))
        with self.assertRaises(ValueError):
            scenario(g,100,42)
    def test_warehouse_reservation(self):
        g=load_warehouse()
        m,_=run(g,5,42,"reservation")
        self.assertGreater(m["completed"],0)
        self.assertEqual(m["conflict_pairs"],0)
        self.assertEqual(m["wall_violations"],0)

if __name__=="__main__":
    unittest.main()
