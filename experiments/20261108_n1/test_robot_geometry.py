"""Geometry regressions: coordinate inversion, asymmetric rear sweep, YAML agreement."""
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'/'tools'))
import robot_geometry as g

class GeometryTests(unittest.TestCase):
    def test_roundtrip_all_headings(self):
        for yaw in [0,math.pi/2,math.pi,-math.pi/2,0.71]:
            center=g.center_from_body(2,3,yaw)
            body=g.body_from_center(*center,yaw)
            self.assertAlmostEqual(body[0],2)
            self.assertAlmostEqual(body[1],3)
    def test_correct_front_and_rear(self):
        self.assertAlmostEqual(g.XMAX,.199)
        self.assertAlmostEqual(g.XMIN,-.521)
        self.assertGreater(g.clearance(.30,0),.10)
        self.assertEqual(g.clearance(-.45,0),0)
    def test_swept_rear_corner(self):
        self.assertGreater(g.clearance(-.35,-.40),0)
        self.assertTrue(g.rotation_conflicts([(-.35,-.40)],math.pi/2,margin=.01))
        self.assertFalse(g.rotation_conflicts([(1,1)],math.pi/2))
    def test_direction_matters(self):
        self.assertTrue(g.rotation_conflicts([(-.35,-.40)],math.pi/2,margin=.01))
        self.assertFalse(g.rotation_conflicts([(-.35,-.40)],-math.pi/2,margin=.01))
    def test_both_costmaps_agree(self):
        import yaml
        cfg=yaml.safe_load((Path(__file__).parent/'nav2_n2.yaml').read_text(encoding='utf-8'))
        import ast
        for key in ['local_costmap','global_costmap']:
            params=cfg[key][key]['ros__parameters']
            for actual,expected in zip(ast.literal_eval(params['footprint']),g.footprint()):
                for a,b in zip(actual,expected): self.assertAlmostEqual(a,b)
            self.assertEqual(params['footprint_padding'],g.PADDING)

if __name__=='__main__':unittest.main()
