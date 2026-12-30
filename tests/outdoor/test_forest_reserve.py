"""Only artificial data by default. No holdout flight input or output."""
import os
from pathlib import Path
import unittest

import numpy as np

from tools.outdoor import forest_reserve as f


def landscape(spread=8.):
    data = {name: np.full((100, 100), -.6, np.float32) for name in
            ("surface_z", "lower_z", "laser_top_z", "laser_low_z")}
    data.update(origin_xy=np.array([-25., -25.]), classes=np.zeros((100, 100), np.uint8))
    for x in (42, 54):
        for y in (45, 54):
            data["surface_z"][y-4:y+5, x-4:x+5] = 12.
            data["laser_top_z"][y, x] += spread
    return data


class Forecast(unittest.TestCase):
    def test_coarse_vertical_returns_alone_never_make_a_tree(self):
        self.assertEqual(len(f.proxies(landscape(), 5.)), 4)
        self.assertEqual(len(f.proxies(landscape(spread=3.), 5.)), 0)
        self.assertEqual(len(f.proxies(landscape(spread=3.), 2.5)), 4)
        for key in ("solid", "structure", "flat"):
            data = landscape()
            if key == "solid":
                data["laser_top_z"][:] = 12.
            elif key == "structure":
                data["classes"][:] = 3
            else:
                data["surface_z"][:] = -.6
            self.assertEqual(len(f.proxies(data, 5.)), 0, key)

    def test_new_stem_requirement_development_and_existing_route_margins(self):
        data = landscape()
        pts = f.proxies(data, 5.)
        blank = np.full((100, 100), 20.)
        new = [[15., 15., 18., 18.]]
        for blocked in (pts[:3], pts[[0, 0, 1, 2]]):
            self.assertFalse(f.screen(data, blocked, new, blank, blank, 3.2))
        self.assertFalse(f.screen(data, pts, [[-8., -8., 8., 8.]], blank, blank, 3.2))
        self.assertFalse(f.screen(data, pts, new, blank*0+.9, blank, 3.2))
        self.assertFalse(f.screen(data, pts, new, blank, blank*0+1.99, 3.2))
        start = np.array([[-9., 0.]])
        self.assertIsNone(f.possible_chords(start, np.array([-1., -1., 1., 1.]),
                                           np.array([-2., 2., -2., 2.]), -1., 1., 0))
        group = f.screen(data, pts, new, blank, blank, 3.2)
        self.assertEqual(len(group), 1)
        box = [-18., -18., 18., 18.]
        stations = [{"enu": [0., 0., 4.45]}]
        row = f.summarize(box, pts, group, stations)
        self.assertEqual((row["groups"], row["disjoint"]), (1, 1))
        self.assertEqual(f.summarize(new[0], pts, group, stations)["groups"], 0)
        self.assertFalse(set(row) - {"min_d_m", "min_h_m", "groups", "disjoint", "min_stations_within_7m"})

    def test_disjoint_capacity_removes_reuse_without_a_greedy_shortcut(self):
        self.assertEqual(f.capacity([]), 0)
        self.assertEqual(f.capacity([(1, 2, 3, 4), (1, 5, 6, 7), (2, 8, 9, 10)]), 2)

    def test_match_counts_are_not_a_bijection_or_a_verified_route(self):
        seen = np.array([[0., 0.], [.45, .45], [3., 3.]])
        report = f.calibration(np.array([[.25, .25]]), seen, [[-5., -5., 5., 5.]])
        self.assertEqual((report["observed_near_predicted"], report["predicted_near_observed"]), (2, 1))

    def test_subcell_separation_is_conservative_and_reserves_the_whole_rectangle(self):
        data = landscape()
        line = dict(start_enu=[-10., .01, 0.], vertices=[[10., .01, 0.]])
        clearance = f.separation(data, [line], [[12., 12., 15., 15.]])
        self.assertLess(clearance[66, 50], 8.25)
        self.assertGreater(clearance[74, 50], 8.25)
        self.assertLess(clearance[76, 76], 0.)


@unittest.skipUnless(os.environ.get("UAV_FOREST_STATIC_AUDIT"), "optional static-only benchmark")
class StaticSurvey(unittest.TestCase):
    def test_legacy_static_six_and_two_reserves(self):
        report = f.study(Path(os.environ["UAV_FOREST_STATIC_AUDIT"]))
        self.assertEqual((report["qualified_routes"], report["existing_primary"]), (0, 20))
        self.assertEqual([r["stations"] for r in report["rectangles"]], [120, 56])
        for check in report["checks"]:
            self.assertEqual(check["calibration"]["observed"], 89)
            first, second = check["regions"]
            self.assertEqual((first["groups"], first["disjoint"]), (5, 2))
            self.assertEqual(second["disjoint"], int(check["spread"] == 2.5))
            for region in (first, second):
                if region["groups"]:
                    self.assertGreaterEqual(region["min_d_m"], 8.25)
                    self.assertGreaterEqual(region["min_h_m"], 2.)


if __name__ == "__main__":
    unittest.main()
