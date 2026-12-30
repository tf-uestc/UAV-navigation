"""Static deployment checks, plus optional verification against a clean EGO tree."""
import os
from pathlib import Path
import subprocess
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
PATCH = ROOT / "external/ego-planner/outdoor-rolling.patch"


class Deployment(unittest.TestCase):
    def test_isolated_patch(self):
        rows = subprocess.check_output(["git", "apply", "--numstat", str(PATCH)],
                                       cwd=ROOT, text=True).splitlines()
        self.assertEqual({row.split("\t")[2] for row in rows}, {
            "src/planner/plan_manage/include/plan_manage/ego_replan_fsm.h",
            "src/planner/plan_manage/include/plan_manage/planner_manager.h",
            "src/planner/plan_manage/src/ego_replan_fsm.cpp",
            "src/planner/plan_manage/src/planner_manager.cpp",
        })
        if os.getenv("UAV_ROLLING_PATCH_BASE"):
            subprocess.run(["git", "apply", "--check", str(PATCH)],
                           cwd=os.environ["UAV_ROLLING_PATCH_BASE"], check=True)

    def test_rolling_is_opt_in_and_horizon_stays_local(self):
        root = ET.parse(ROOT / "adapters/airsim/planner.launch").getroot()
        self.assertEqual(root.find("arg[@name='rolling']").get("default"), "E0")
        self.assertEqual(root.find("include/arg[@name='require_known_space']").get("value"), "true")
        self.assertGreaterEqual(float(root.find("include/arg[@name='obstacle_inflation']").get("value")), .35)
        group, = [g for g in root.findall("group") if "arg('rolling')" in g.get("if", "")]
        params = {item.get("name").split("ego_planner_node/")[1]:
                  float(item.get("value")) for item in group.findall("param")}
        self.assertIn("!= 'E0'", group.get("if"))
        self.assertEqual(params["manager/planning_horizon"], params["fsm/planning_horizon"])
        self.assertLess(params["fsm/thresh_replan"] + .8, params["fsm/planning_horizon"])
        self.assertLess(params["fsm/planning_horizon"], 4.5)
        for axis in "xy":
            self.assertGreater(params["grid_map/map_size_" + axis] / 2, 50 + params["fsm/planning_horizon"])
        self.assertGreaterEqual(params["fsm/emergency_time_"], 1.)


if __name__ == "__main__":
    unittest.main()
