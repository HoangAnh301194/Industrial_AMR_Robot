import unittest
from factory_delivery_amr_fleet.core import Fleet, parse_task

def task(id, goals=None):
    return parse_task({"id":id,"goals":goals or [[2,0,0],[4,0,0]]})

class FleetTests(unittest.TestCase):
    def setUp(self):
        self.f = Fleet(["amr_1","amr_2"])
        self.poses = {"amr_1":(0,0),"amr_2":(3,0)}
    def test_nearest(self):
        self.f.submit(task("a"))
        self.assertEqual(self.f.dispatch(self.poses),("amr_2",(2,0,0)))
    def test_exclusive_fifo(self):
        self.f.submit(task("a"))
        self.f.submit(task("b"))
        self.f.dispatch(self.poses)
        self.assertIsNone(self.f.dispatch(self.poses))
        self.assertEqual(self.f.finish_goal(True),("amr_2",(4,0,0)))
        self.assertIsNone(self.f.dispatch(self.poses))
        self.f.finish_goal(True)
        self.assertEqual(self.f.completed,["a"])
        self.assertIsNotNone(self.f.dispatch(self.poses))
        self.assertEqual(self.f.active[1].id,"b")
    def test_missing_pose(self):
        self.f.submit(task("a"))
        self.assertIsNone(self.f.dispatch({"amr_1":(0,0)}))
        self.assertEqual(len(self.f.queue),1)
    def test_failure_latches(self):
        self.f.submit(task("a"))
        self.f.submit(task("b"))
        self.f.dispatch(self.poses)
        self.f.finish_goal(False)
        self.assertTrue(self.f.blocked)
        self.assertIsNotNone(self.f.active)
        self.assertEqual(self.f.failed,["a"])
        self.assertIsNone(self.f.dispatch(self.poses))
    def test_duplicates(self):
        self.f.submit(task("a"))
        with self.assertRaises(ValueError):
            self.f.submit(task("a"))
    def test_invalid(self):
        for data in ({},{"id":"a","goals":[]},{"id":"a","goals":[[1,2,float("nan")]]},{"id":"a","goals":[[True,0,0]]}):
            with self.assertRaises(ValueError):
                parse_task(data)
    def test_tie_break(self):
        self.f.submit(task("a",[[0,0,0]]))
        self.assertEqual(self.f.dispatch({"amr_1":(-1,0),"amr_2":(1,0)})[0],"amr_1")

if __name__ == "__main__":
    unittest.main()
