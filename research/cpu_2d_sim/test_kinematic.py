import math
import unittest
from simulator import Grid,load_warehouse,scenario,plan
from kinematic_sim import Config,integrate,wheels,execute

class KinematicTests(unittest.TestCase):
    def test_straight(self):
        x,y,h=integrate((0,0,math.pi/2),.5,0,2)
        self.assertAlmostEqual(x,0)
        self.assertAlmostEqual(y,1)
    def test_rotation(self):
        x,y,h=integrate((2,3,0),0,math.pi/2,2)
        self.assertAlmostEqual(x,2)
        self.assertAlmostEqual(y,3)
        self.assertAlmostEqual(abs(h),math.pi)
    def test_arc(self):
        x,y,h=integrate((0,0,0),1,1,math.pi/2)
        self.assertAlmostEqual(x,1)
        self.assertAlmostEqual(y,1)
        self.assertAlmostEqual(h,math.pi/2)
    def test_wheels_inverse(self):
        c=Config();v=.3;w=-.7
        l,r=wheels(v,w,c)
        self.assertAlmostEqual(c.wheel_radius*(l+r)/2,v)
        self.assertAlmostEqual(c.wheel_radius*(r-l)/c.wheel_separation,w)
    def test_turn_and_wait(self):
        g=Grid(8,8,frozenset(),.5)
        p=[[(1,1),(1,2),(1,2),(2,2)]]
        m,t=execute(g,p,[True],[(2,2)],initial_headings=[-math.pi/2])
        self.assertEqual(m["completed"],1)
        self.assertAlmostEqual(m["makespan_s"],9)
        self.assertLess(m["max_tracking_error_m"],1e-8)
        self.assertAlmostEqual(m["distance_m"],1)
        self.assertLessEqual(m["max_v_mps"],.5+1e-10)
        self.assertLessEqual(m["max_omega_radps"],math.pi/2+1e-10)
        for s in t["samples"]:
            for v,w,l,r in s["commands"]:
                self.assertTrue(abs(v)<1e-10 or abs(w)<1e-10)
    def test_swap_detected(self):
        g=Grid(6,6,frozenset(),1.)
        m,_=execute(g,[[(1,1),(2,1)],[(2,1),(1,1)]],[True,True],[(2,1),(1,1)],Config(separation=.5))
        self.assertEqual(m["conflict_pairs"],1)
        self.assertAlmostEqual(m["min_separation_m"],0)
    def test_four_warehouse(self):
        g=load_warehouse()
        for seed in (43,44,50):
            starts,goals=scenario(g,4,seed)
            paths,s,_=plan(g,starts,goals,"adaptive_peer")
            m,t=execute(g,paths,s,goals,initial_headings=[0,math.pi/2,math.pi,-math.pi/2])
            self.assertEqual(m["completed"],4)
            self.assertEqual(m["conflict_pairs"],0)
            self.assertGreaterEqual(m["min_separation_m"],1.2)
            self.assertLess(m["max_arrival_error_m"],1e-8)
            self.assertLess(m["max_tracking_error_m"],1e-8)
    def test_reject_invalid_edge(self):
        g=Grid(5,5,frozenset(),.5)
        with self.assertRaises(ValueError):
            execute(g,[[(0,0),(1,1)]],[True],[(1,1)])

if __name__=="__main__":
    unittest.main()
