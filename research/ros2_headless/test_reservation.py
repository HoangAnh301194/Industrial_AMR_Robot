import unittest
import reservation as r

class ReservationTests(unittest.TestCase):
    def test_crossing_conflicts(self):
        for i in (0,1):
            for j in (2,3):
                self.assertFalse(r.compatible(i,j))
                self.assertAlmostEqual(r.corridor_distance(i,j),0.)
    def test_parallel(self):
        self.assertTrue(r.compatible(0,1));self.assertTrue(r.compatible(2,3))
        self.assertEqual(r.choose(range(4),r.STARTS),[0,1])
        poses=[r.GOALS[0],r.GOALS[1],r.STARTS[2],r.STARTS[3]]
        self.assertEqual(r.choose([2,3],poses),[2,3])
    def test_invalid(self):
        self.assertFalse(r.grant_valid([0,2],r.STARTS))
        self.assertFalse(r.grant_valid([0,0],r.STARTS))
        self.assertFalse(r.grant_valid([4],r.STARTS))
        poses=list(r.STARTS);poses[3]=(0.,-1.25,0.)
        self.assertFalse(r.grant_valid([0],poses))
    def test_corridor(self):
        self.assertTrue(r.inside(0,(0.,-1.25)))
        self.assertFalse(r.inside(0,(0.,0.)))
    def test_collinear(self):
        self.assertEqual(r.segment_distance((0,0),(2,0),(1,0),(3,0)),0.)
        self.assertEqual(r.segment_distance((0,0),(1,0),(2,0),(3,0)),1.)
if __name__=="__main__":unittest.main()
