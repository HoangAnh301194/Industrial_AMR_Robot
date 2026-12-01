import unittest
from factory_delivery_amr_fleet.manifest import validate_manifest
class ManifestTests(unittest.TestCase):
    def sample(self):
        return dict(schema=1,frame="map",mode="serial_nav2_demo",dynamic_event_included=False,
                    robots=[dict(name=f"amr_{i}",start=[i,0],goal=[i,1,0]) for i in range(1,5)])
    def test_valid(self):
        self.assertEqual(len(validate_manifest(self.sample())),4)
    def test_duplicate(self):
        d=self.sample();d["robots"][1]["name"]="amr_1"
        with self.assertRaises(ValueError):validate_manifest(d)
    def test_dynamic_rejected(self):
        d=self.sample();d["dynamic_event_included"]=True
        with self.assertRaises(ValueError):validate_manifest(d)
    def test_nan(self):
        d=self.sample();d["robots"][0]["goal"][0]=float("nan")
        with self.assertRaises(ValueError):validate_manifest(d)
