"""Offline checks against the delivered patch, independent of an installed ROS."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
PATCH = ROOT / "external/ego-planner/outdoor-grid.patch"
PLAN_ENV = "src/planner/plan_env/"
HEADER = PLAN_ENV + "include/plan_env/outdoor_lidar.h"


def sections():
    result = {}
    for section in PATCH.read_text(encoding="utf-8").split("diff --git ")[1:]:
        line, body = section.split("\n", 1)
        name = line.split(" b/")[1]
        result[name] = "\n".join(s[1:] for s in body.splitlines()
                                 if s[:1] in (" ", "+") and not s.startswith("+++"))
    return result


class OutdoorGridPatchTests(unittest.TestCase):
    def setUp(self):
        self.files = sections()
        self.header = self.files[PLAN_ENV + "include/plan_env/grid_map.h"]
        self.cpp = self.files[PLAN_ENV + "src/grid_map.cpp"]
        self.fusion = self.cpp.split("void GridMap::updateOutdoorLidar(", 1)[1].split(
            "bool GridMap::integrateLidar()", 1)[0]

    def test_incremental_scope_and_mode_separation(self):
        self.assertEqual(set(self.files), {PLAN_ENV + "src/grid_map.cpp",
                                          PLAN_ENV + "include/plan_env/grid_map.h", HEADER})
        self.assertIn('param("grid_map/outdoor_lidar", outdoor_lidar_, false)', self.cpp)
        self.assertIn("!use_lidar_ || enable_independent_cloud", self.cpp)
        self.assertIn("mp_.max_ray_length_ <= 7.5", self.cpp)
        self.assertIn("mp_.max_ray_length_ <= 4.5", self.cpp)
        self.assertIn('setParam("grid_map/lidar_model", outdoor_lidar_ ? 2 : 1)', self.cpp)
        self.assertIn("if (!outdoor_lidar_) {\n    md_.occupancy_buffer_", self.cpp)
        self.assertIn("if (!outdoor_lidar_)\n    occ_timer_", self.cpp)
        self.assertNotIn("projectDepthImage", self.fusion)
        self.assertNotIn("depth_pose_valid_", self.fusion)
        self.assertNotIn("has_first_depth_", self.fusion)

    def test_pair_and_measurement_admission(self):
        for guard in ("stamp <= lidar_fused_", "stamp <= lidar_pending_",
                      "pose->header.stamp != stamp", "pose->header.frame_id != mp_.frame_id_",
                      'cloud->header.frame_id != "airsim_lidar"', "cloud->height != 1",
                      "cloud->width < 8", "outdoor_lidar_ ? 65536u : 16384u",
                      "cloud->is_bigendian", "cloud->point_step != 12",
                      "cloud->data.size() != cloud->row_step", "outdoor_lidar::validRay"):
            self.assertIn(guard, self.cpp)
        self.assertLess(self.cpp.index("outdoor_lidar::validRay"), self.cpp.index("axes * ray"))
        self.assertIn("if (outdoor_lidar_) updateOutdoorLidar(rotation.normalized())", self.cpp)
        self.assertIn("!isInMap(lidar_origin_)", self.fusion)

    def test_publish_after_completed_valid_fusion_only(self):
        sequence = ["outdoor_next_.begin", "outdoor_next_.trace", "!outdoor_next_.observed()",
                    "outdoor_next_.finish", "age < 0.0 || age > 0.35", "std::swap(outdoor_map_",
                    "md_.camera_pos_ = lidar_origin_", "md_.has_odom_ = true",
                    "md_.has_cloud_ = true", "lidar_fused_ = lidar_pending_",
                    "map_wall_ = ros::WallTime::now()", "ack.stamp = lidar_fused_",
                    "lidar_ack_.publish(ack)"]
        offsets = [self.fusion.index(item) for item in sequence]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("lidar_fused_.isZero() || age < 0.0 || age >= timeout", self.header)
        self.assertIn("use_lidar_ && md_.has_odom_ && md_.has_cloud_", self.header)
        self.assertIn("age >= 0.0 && age < timeout", self.header)
        self.assertIn("depth_pose_valid_ && hasDepthObservation()", self.header)

    def test_unknown_and_inflation_are_separate(self):
        self.assertIn("outdoor_map_.evidence(outdoorCell(id)) == 0", self.header)
        self.assertIn("outdoor_map_.evidence(outdoorCell(id)) == 1 && !outdoor_map_.inflated",
                      self.header)
        self.assertIn("evidence == 0 ? -1", self.header)
        self.assertIn("outdoor_map_.inflated(outdoorCell(id)) ? 1 : 0", self.header)
        self.assertIn("mp_.max_ray_length_ / range", self.fusion)
        self.assertIn("range <= mp_.max_ray_length_", self.fusion)

    @unittest.skipUnless(shutil.which("g++"), "a C++14 compiler is needed for voxel tests")
    def test_compiled_window(self):
        with tempfile.TemporaryDirectory() as workspace:
            tmp = Path(workspace)
            header = tmp / HEADER
            header.parent.mkdir(parents=True)
            header.write_text(self.files[HEADER] + "\n", encoding="utf-8")
            (tmp / "test.cpp").write_text(CPP_TEST, encoding="utf-8")
            subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-O3",
                            "-Isrc/planner/plan_env/include", "test.cpp", "-o", "window.exe"],
                           cwd=tmp, check=True)
            subprocess.run([str(tmp / "window.exe")], cwd=tmp, check=True, timeout=30)


CPP_TEST = r"""
#include <plan_env/outdoor_lidar.h>
#include <cassert>
#include <chrono>
#include <iostream>
#include <random>
using namespace outdoor_lidar;

void acceptance() {
  assert(validRay(.14999, 0., 0.) && validRay(70.05, 0., 0.));
  assert(!validRay(.149, 0., 0.) && !validRay(70.051, 0., 0.));
  assert(!validRay(0., NAN, 0.) && !validRay(INFINITY, 0., 0.));
  for (double angle : {-53., -52., 0., 7., 8., -53.1, 8.1}) {
    const double a = angle * std::acos(-1.) / 180.;
    assert(validRay(std::cos(a), 0., std::sin(a)) == (angle >= -53. && angle <= 8.));
  }
}

void persistence() {
  const XYZ start{{5.5, 5.5, 5.5}};
  const Cell lo{{0, 0, 0}}, hi{{20, 20, 20}}, wall{{10, 5, 5}};
  Window prior, next;
  next.begin(lo, hi);
  assert(!next.observed());
  next.trace(start, {{5., 0., 0.}}, 1., true);
  next.trace(start, {{20., 0., 0.}}, .5, false);
  next.finish(prior, 2, 17, false);
  assert(next.observed() && next.evidence(wall) == 4);
  assert(next.evidence({{5, 5, 5}}) == 1 && next.evidence({{15, 5, 5}}) == 1);
  assert(next.evidence({{16, 5, 5}}) == 0 && next.evidence({{5, 6, 5}}) == 0);
  assert(next.inflated({{8, 7, 7}}) && !next.inflated({{7, 7, 7}}));
  assert(next.inflated({{2, 2, 17}}) && next.evidence({{2, 2, 17}}) == 0);
  std::swap(next, prior);
  next.begin(lo, hi);
  next.trace(start, {{0., 8., 0.}}, 1., true);
  next.finish(prior, 2, 17, false);
  assert(next.evidence({{14, 5, 5}}) == 0 && next.evidence(wall) == 4);
  assert(next.inflated(wall) && next.evidence({{5, 14, 5}}) == 0);
  for (int count = 3; count >= 1; --count) {
    std::swap(next, prior);
    next.begin({{2, 0, 0}}, {{22, 20, 20}});
    for (int i = 0; i < 40; ++i) next.trace(start, {{20., 0., 0.}}, .5, false);
    next.finish(prior, 2, 17, true);
    assert(next.evidence(wall) == count);
    assert(next.inflated(wall) == (count > 1));
    assert(next.evidence({{1, 0, 0}}) == 0);
  }
}

void boundaries() {
  Window old, next;
  next.begin({{0, 0, 0}}, {{10, 10, 10}});
  next.trace({{5., 5., 5.}}, {{-4., -4., 0.}}, 1., true);
  next.finish(old, 1, -1, false);
  assert(next.evidence({{4, 4, 5}}) == 1 && next.evidence({{1, 1, 5}}) == 4);
  assert(next.evidence({{5, 5, 5}}) == 0 && next.evidence({{4, 3, 5}}) == 0);
  // A measured segment crosses (3,2,1) briefly between two sample steps.
  next.begin({{0, 0, 0}}, {{10, 10, 10}});
  next.trace({{1.1, 1.05, 1.5}}, {{8., 8., 0.}}, 1., true);
  next.finish(old, 0, -1, false);
  assert(next.evidence({{3, 2, 1}}) == 1 && next.evidence({{2, 3, 1}}) == 0);
}

// Independent segment/box intersection oracle, without DDA.
void compare_intersections() {
  std::mt19937 gen(941);
  std::uniform_real_distribution<double> origin(3., 9.), direction(-16., 16.);
  Window previous, w;
  for (int sample = 0; sample < 128; ++sample) {
    XYZ start{{origin(gen), origin(gen), origin(gen)}};
    XYZ ray{{direction(gen), direction(gen), direction(gen)}};
    const double limit = sample % 2 ? 1. : .58;
    w.begin({{0, 0, 0}}, {{12, 12, 12}});
    w.trace(start, ray, limit, limit == 1.);
    w.finish(previous, 0, -1, false);
    for (int x = 0; x < 13; ++x) for (int y = 0; y < 13; ++y) for (int z = 0; z < 13; ++z) {
      Cell cell{{x, y, z}};
      double enter = 0., leave = limit;
      bool hit = limit == 1.;
      for (int d = 0; d < 3; ++d) {
        hit &= cell[d] == std::floor(start[d] + ray[d]);
        const double a = (cell[d] - start[d]) / ray[d];
        const double b = (cell[d] + 1 - start[d]) / ray[d];
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
      }
      assert(w.evidence(cell) == (hit ? 4 : (leave > enter ? 1 : 0)));
    }
  }
}

void benchmark(int count) {
  std::vector<XYZ> rays;
  const double pi = std::acos(-1.);
  for (int i = 0; i < count; ++i) {
    const double az = 2*pi*i/count, el = (-52. + 59.*(i%64)/63.)*pi/180.;
    rays.push_back({{75.*std::cos(az)*std::cos(el), 75.*std::sin(az)*std::cos(el),
                     75.*std::sin(el)}});
  }
  std::vector<double> elapsed;
  Window old, next;
  for (int frame = 0; frame < 12; ++frame) {
    auto start = std::chrono::steady_clock::now();
    next.begin({{480, 480, 0}}, {{640, 640, 79}});
    for (const auto& ray : rays) next.trace({{560.5, 560.5, 40.5}}, ray, 1., true);
    next.finish(old, 4, 78, true);
    assert(next.evidence({{560, 560, 40}}) == 1 && next.evidence({{560, 560, 71}}) == 0);
    std::swap(next, old);
    const auto delta = std::chrono::steady_clock::now() - start;
    if (frame >= 2) elapsed.push_back(std::chrono::duration<double, std::milli>(delta).count());
  }
  std::sort(elapsed.begin(), elapsed.end());
  std::cout << "C++ window, rays=" << count << " median_ms=" << (elapsed[4]+elapsed[5])/2.
            << " max_ms=" << elapsed.back() << std::endl;
}

int main() {
  acceptance();
  persistence();
  boundaries();
  compare_intersections();
  benchmark(18431);
  benchmark(65536);
}
"""


if __name__ == "__main__":
    unittest.main()
