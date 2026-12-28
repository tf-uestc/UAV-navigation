import unittest
import numpy as np
from tools.experiments.prompt_decision.visibility import ray_difference


class VisibilityTests(unittest.TestCase):
    def setUp(self):
        self.frame = dict(pose=[1,2,3,0], optical_to_world=[[1,0,0],[0,0,1],[0,-1,0]], depth_type="range")
        self.k = [5,0,5,0,5,5,0,0,1]
        self.d = np.full((11,11),5.)

    def check_ray(self, xyz):
        return ray_difference(self.frame, self.k, self.d, xyz, 20)

    def test_camera_translation_and_rotation(self):
        self.assertEqual(self.check_ray([7,1,-3]),(True,0.))
        self.assertEqual(self.check_ray([2,1,-3]),(False,None))
        self.assertEqual(self.check_ray([1,1,-3]),(False,None))
        self.assertEqual(self.check_ray([7,8,-3]),(False,None))

    def test_planar_and_range(self):
        self.assertEqual(self.check_ray([6,4,-3]),(True,0.))
        self.frame["depth_type"]="planar"
        self.assertEqual(self.check_ray([6,4,-3]),(True,1.))

    def test_missing_depth_and_robust_median(self):
        self.d[4:7,4:7] = 20.
        self.assertEqual(self.check_ray([7,1,-3]),(True,None))
        self.d[5,4:7] = [5., 5., np.nan]
        self.assertEqual(self.check_ray([7,1,-3]),(True,None))
        self.d[5,6] = 1.
        self.assertEqual(self.check_ray([7,1,-3]),(True,0.))

    def test_sensor_contract(self):
        self.frame["depth_type"]="unsupported"
        with self.assertRaises(ValueError):
            self.check_ray([7,1,-3])


if __name__=="__main__":
    unittest.main()
