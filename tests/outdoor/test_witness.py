"""No ROS installation, vehicle, or server. Compile the exact two delivered C++ headers."""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import zlib

import numpy as np

from tools.outdoor.witness import (FRAME, MAGIC, Binding, Grid, Witness, WitnessError,
                                   summarize, unknown_to_observed)


ROOT = Path(__file__).resolve().parents[2]
PATCHES = ROOT / "external/ego-planner"
SESSION = "12345678-1234-4123-8123-123456789012"
NS = 1_800_000_000_000_000_123


def section(patch, filename, *, original=False):
    text = (PATCHES / patch).read_text(encoding="utf-8")
    body = text.split(" b/src/planner/" + filename + "\n", 1)[1].split("diff --git ", 1)[0]
    sign = "-" if original else "+"
    return "\n".join(line[1:] for line in body.splitlines()
                     if line.startswith((sign, " ")) and not line.startswith(sign * 3))


def packet(metadata, data=b""):
    raw = json.dumps(metadata).encode() + b"\n" + data
    payload = zlib.compress(raw)
    return FRAME.pack(len(payload), len(raw), zlib.crc32(raw)) + payload


def grid(**changes):
    meta = dict(kind="grid", session=SESSION, seq=1, dropped_grids=0, dropped_splines=0,
                fresh=True, previous_fresh=False, scan_ns=NS, fusion_ros_ns=NS + 1,
                fusion_wall_ns=NS + 1000, resolution=0.1, origin=[0, 0, 0],
                lo=[0, 0, 9], shape=[1, 1, 3], window_lo=[0, 0, 0], window_hi=[0, 0, 11],
                laser_xyz=[0.05, 0.05, 1.05], laser_xyzw=[0, 0, 0, 1], inflation_m=0.1,
                inflation_cells=1, ceiling_index=-1, max_ray_m=7.5, point_count=8,
                cloud_crc32=0, embedded=False, base_scan_ns=0)
    meta.update(changes)
    return meta


class ReadingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.file = Path(tmp.name) / "sample.ogw"
        self.first = packet(grid(), b"\x18\x0c")
        self.footer = packet(dict(kind="end", session=SESSION, seq=2, dropped_grids=0,
                                  dropped_splines=0, grids=1))

    def read(self, contents):
        self.file.write_bytes(MAGIC + contents)
        log = Witness(self.file)
        return list(log), log

    def test_even_low_nibble_odd_high_nibble_and_inflated_unknown(self):
        (snapshot,), log = self.read(self.first + self.footer)
        self.assertTrue(log.complete)
        self.assertEqual(snapshot.voxels.shape, (1, 1, 3))
        self.assertFalse(snapshot.voxels.flags.writeable)
        self.assertEqual(snapshot.voxel([0, 0, 0.95]), (0, True))
        self.assertEqual(snapshot.voxel([0, 0, 1.05]), (1, False))
        self.assertEqual(snapshot.voxel([0, 0, 1.15]), (4, True))
        self.assertIsNone(snapshot.voxel([-0.01, 0, 1.05]))
        self.assertIsNone(snapshot.voxel([0, 0, 1.25]))
        self.assertEqual(snapshot.metadata["scan_ns"], NS)

    def test_interrupted_footer_or_next_payload_keeps_complete_prefix(self):
        for tail in (b"", self.footer[:3], self.footer[:-1], self.first[:20]):
            (snapshot,), log = self.read(self.first + tail)
            self.assertIsInstance(snapshot, Grid)
            self.assertFalse(log.complete)
            self.assertTrue(log.tail_error)
        self.file.write_bytes(MAGIC[:4])
        self.assertFalse(summarize(self.file)["complete"])

    def test_corrupt_complete_packet_oversize_and_trailing_data_fail(self):
        bad = bytearray(self.first)
        bad[8] ^= 1
        cases = [bad, FRAME.pack(7 << 20, 42, 0), FRAME.pack(5, 7 << 20, 0),
                 self.first + self.footer + b"x", packet(grid(), b"\xf0\x00"),
                 packet(grid(), b"\x18\x1c"), packet(grid(), b"\0"),
                 packet(grid(embedded=True), bytes(2 + 96)), packet(grid(shape=[1, 1, 2]), b"\x00")]
        for content in cases:
            with self.subTest(sample=bytes(content[:12])), self.assertRaises(WitnessError):
                self.read(content)

    def test_session_switch_unexplained_gap_and_missing_base_fail(self):
        for overrides in (dict(seq=3), dict(session=SESSION[:-1] + "3"),
                          dict(base_scan_ns=NS - 1), dict(scan_ns=NS)):
            changes = dict(seq=2, scan_ns=NS + 100, base_scan_ns=NS)
            changes.update(overrides)
            with self.subTest(changes=changes), self.assertRaises(WitnessError):
                self.read(self.first + packet(grid(**changes), b"\0\0"))

    def test_empty_slice_never_invents_data(self):
        no_z = grid(lo=[0, 0, 22], window_lo=[0, 0, 22], window_hi=[0, 0, 30], shape=[1, 1, 0])
        (record,), log = self.read(packet(no_z) + self.footer)
        self.assertTrue(log.complete)
        self.assertEqual(record.voxels.size, 0)
        self.assertIsNone(record.voxel([0, 0, 1.45]))

    def test_inflation_only_changes_do_not_count_as_observed(self):
        first, other = (grid(), grid(seq=2, scan_ns=NS+50, base_scan_ns=NS))
        (one, two), _ = self.read(packet(first, b"\x08\0") + packet(other, b"\x88\0"))
        self.assertEqual(unknown_to_observed(one, two), 0)
        for override in (dict(session=SESSION[:-1] + "5"), dict(dropped_grids=2), dict(scan_ns=NS)):
            with self.assertRaises(WitnessError):
                unknown_to_observed(one, Grid(dict(two.metadata, **override), two.voxels, None))

    def test_logging_follows_success_and_does_not_modify_guards(self):
        patch = "outdoor-witness.patch"
        cpp = section(patch, "plan_env/src/grid_map.cpp")
        fsm = section(patch, "plan_manage/src/ego_replan_fsm.cpp")
        node = section(patch, "plan_manage/src/ego_planner_node.cpp")
        self.assertIn("if (!outdoor_lidar_ || witness_) return;", cpp)
        self.assertIn('param<std::string>("grid_map/outdoor_witness_dir", dir, "")', cpp)
        self.assertIn('param("grid_map/outdoor_witness_cloud", embed, true)', cpp)
        self.assertIn("g.lo[2] = std::max(lo.z(), index(0.90))", cpp)
        self.assertIn("std::min(hi.z(), index(2.00))", cpp)
        self.assertLess(cpp.index("lidar_ack_.publish(ack)"), cpp.index("witness_->grid("))
        self.assertIn("cp.scan_ns = lidar_fused_.toNSec()", cpp)
        self.assertIn("cp.validation_ros_ns = ros::Time::now().toNSec()", cpp)
        self.assertNotIn("start_time_", cpp)
        self.assertIn("if (managed_ && require_known_space_)", fsm)
        refs = ["managedStop(", "witnessCheckpoint()", "guarded_start_ = odom_pos_",
                "bspline_pub_.publish(bspline)", "witnessSpline("]
        order = [fsm.index(ref) for ref in refs]
        self.assertEqual(order, sorted(order))
        self.assertEqual(fsm.count("witnessSpline("), 1)
        self.assertLess(node.index("ros::spin()"), node.index("finishWitness()"))
        deletions = [line for line in (PATCHES / patch).read_text().splitlines()
                     if line.startswith("-") and not line.startswith("---")]
        self.assertTrue(all("updateOutdoorLidar" in line for line in deletions), deletions)


@unittest.skipUnless(shutil.which("g++"), "requires C++14 and zlib headers")
class CppRoundTripTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.tmp = Path(tmp.name)
        for patch, header in (("outdoor-grid.patch", "outdoor_lidar.h"),
                              ("outdoor-witness.patch", "outdoor_witness.h")):
            filename = "plan_env/include/plan_env/" + header
            content = section(patch, filename)
            if header == "outdoor_lidar.h":
                before = section("outdoor-witness.patch", filename, original=True)
                if content.count(before) != 1:
                    raise ValueError("the incremental witness hunk must apply exactly once")
                content = content.replace(before, section("outdoor-witness.patch", filename))
            (cls.tmp / header).write_text(content + "\n", encoding="utf-8")
        (cls.tmp / "fixture.cpp").write_text(CPP_FIXTURE, encoding="utf-8")
        subprocess.run(["g++", "-std=c++14", "-O3", "-Wall", "-Wextra", "-Werror",
                        "fixture.cpp", "-pthread", "-lz", "-o", "fixture.exe"],
                       check=True, cwd=cls.tmp)
        subprocess.run([str(cls.tmp / "fixture.exe")], check=True, cwd=cls.tmp, timeout=30)
        cls.path = cls.tmp / (SESSION + ".ogw")
        cls.log = Witness(cls.path)
        cls.records = list(cls.log)

    def test_exact_timestamp_pose_guard_and_different_session(self):
        one, binding, two, three = self.records
        self.assertIsInstance(binding, Binding)
        self.assertIs(binding.grid, one)
        self.assertEqual(binding.metadata["goal"], 2**60 + 5)
        self.assertEqual(binding.metadata["trajectory"], 41)
        self.assertEqual(binding.metadata["validation_ros_ns"], NS + 73)
        self.assertEqual(binding.metadata["scan_ns"], NS)
        self.assertEqual(binding.sample([0.55, 0.85, 1.05]), "unknown_at_anchor")
        self.assertEqual(binding.sample([0.55, 0.95, 1.05]), "unknown_in_body")
        self.assertEqual(binding.sample([0.55, 0.85, 0.95]), "unknown")
        self.assertEqual(binding.sample([0.65, 0.85, 1.05]), "inflated")
        self.assertEqual(binding.sample([0.55, 0.85, 1.5]), "outside_slice")
        stale = Binding(dict(binding.metadata, fresh=False), one)
        self.assertEqual(stale.sample([0.55, 0.85, 1.05]), "stale")
        self.assertTrue(self.log.complete)
        self.assertEqual(self.log.unbound, 0)
        self.assertNotEqual(two.metadata["scan_ns"], three.metadata["scan_ns"])

    def test_measured_cloud_once_and_moving_xyz_window(self):
        one, _, two, three = self.records
        self.assertEqual(one.cloud_xyz.shape, (8, 3))
        self.assertFalse(one.cloud_xyz.flags.writeable)
        np.testing.assert_array_equal(one.cloud_xyz[:, 0], np.arange(1, 9))
        self.assertIsNone(two.cloud_xyz)
        self.assertIsNone(three.cloud_xyz)
        self.assertNotEqual(one.metadata["cloud_crc32"], two.metadata["cloud_crc32"])
        self.assertEqual(one.voxels.shape, (3, 3, 3))
        expected = np.zeros((3, 3, 3), dtype=np.uint8)
        expected[1:] = 8
        expected[1, 1, 1] |= 1
        expected[2, 1, 1] |= 4
        np.testing.assert_array_equal(one.voxels, expected)
        expected.fill(0)
        expected[:2] = 8
        expected[0, 1, 1] |= 4
        expected[1:, 1, 1] |= 1
        np.testing.assert_array_equal(two.voxels, expected)
        self.assertEqual(two.metadata["base_scan_ns"], one.metadata["scan_ns"])
        self.assertEqual(unknown_to_observed(one, two), 1)
        expected = np.zeros((4, 3, 5), dtype=np.uint8)
        expected[:2, :2, :2] = 8
        expected[0, 0, 0] |= 3
        expected[1:3, 0, 0] |= 1
        np.testing.assert_array_equal(three.voxels, expected)
        self.assertEqual(unknown_to_observed(two, three), 0)
        report = summarize(self.path)
        self.assertEqual(report["embedded_clouds"], 1)
        self.assertEqual(report["unknown_to_observed"], 1)
        self.assertEqual(report["grids"], 3)
        self.assertEqual(report["splines"], 1)

    def test_drop_counts_do_not_silently_reassociate_spline(self):
        log = Witness(self.tmp / (SESSION[:-1] + "3.ogw"))
        one, missing, two = list(log)
        self.assertIsNone(one.cloud_xyz)
        self.assertIsNone(missing.grid)
        self.assertEqual(missing.sample([0, 0, 0]), "unbound")
        self.assertEqual(two.metadata["base_scan_ns"], 0)
        self.assertEqual(log.unbound, 1)
        self.assertEqual(log.dropped_grids, 1)
        self.assertTrue(log.complete)
        self.assertEqual(summarize(log.path)["skipped_pairs"], 1)

    @unittest.skipUnless(os.environ.get("OGW_BENCHMARK") == "1", "optional 601-frame simulation")
    def test_synthetic_moving_window(self):
        subprocess.run([str(self.tmp / "fixture.exe"), "benchmark"], check=True,
                       cwd=self.tmp, timeout=180)
        report = summarize(self.tmp / (SESSION[:-1] + "4.ogw"))
        print(json.dumps(report))
        self.assertTrue(report["complete"])
        self.assertEqual(report["dropped_grids"], 0)
        self.assertEqual(report["grids"], 601)
        self.assertEqual(report["embedded_clouds"], 1)
        self.assertGreater(report["unknown_to_observed"], 0)


CPP_FIXTURE = r"""
#include "outdoor_lidar.h"
#include "outdoor_witness.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace outdoor_witness;
using outdoor_lidar::Window;
const std::string session = "12345678-1234-4123-8123-123456789012";
const std::uint64_t ns = 1800000000000000123ULL;

// Simulated 10 Hz path, 0.32 m/s, flat ground and two parallel walls.
// ROS/wall stamps are synthetic. The elapsed snapshot-copy times use a real clock.
void benchmark() {
  Writer writer(".", session.substr(0, 35) + "4", true);
  Grid g;
  g.origin = {{-56., -56., -4.}};
  g.resolution = 0.1;
  g.max_ray_m = 7.5;
  g.inflation_m = 0.4;
  g.inflation_cells = 4;
  g.ceiling_index = 78;
  g.laser_xyzw = {{0, 0, 0, 1}};
  g.point_count = 18431;
  g.shape = {{161, 161, 12}};
  g.fresh = true;
  Bytes cloud(g.point_count * 12);
  const double pi = std::acos(-1.);
  Window previous, next;
  std::vector<double> times;
  for (int frame = 0; frame <= 600; ++frame) {
    g.scan_ns = ns + 100000000ULL * frame;
    g.fusion_ros_ns = g.scan_ns + 5000000;
    g.fusion_wall_ns = g.scan_ns + 7000000;
    g.previous_fresh = frame != 0;
    g.laser_xyz = {{-10. + 0.032 * frame, 0.5 * std::sin(frame * 0.01), 1.37}};
    XYZ sensor{{560. + 10. * g.laser_xyz[0], 560. + 10. * g.laser_xyz[1], 53.7}};
    g.window_lo = {{int(sensor[0])-80, int(sensor[1])-80, 13}};
    g.window_hi = {{int(sensor[0])+80, int(sensor[1])+80, 79}};
    g.lo = {{g.window_lo[0], g.window_lo[1], 49}};
    next.begin(g.window_lo, g.window_hi);
    for (unsigned i = 0; i < g.point_count; ++i) {
      const double az = 2*pi*i/g.point_count + frame*0.0017;
      const double el = (-52. + 59.*(i%64)/63.)*pi/180.;
      const double x = std::cos(az)*std::cos(el), y = std::sin(az)*std::cos(el), z = std::sin(el);
      double distance = 30.;
      if (z < 0.) distance = std::min(distance, -1.37/z);
      if (std::abs(y) > 1.e-9)
        distance = std::min(distance, (std::copysign(4., y) - g.laser_xyz[1])/y);
      const float ray[] = {float(distance*x), float(distance*y), float(distance*z)};
      std::memcpy(&cloud[i*12], ray, sizeof ray);
      next.trace(sensor, {{10.*ray[0], 10.*ray[1], 10.*ray[2]}},
                 std::min(1., 7.5/distance), distance <= 7.5);
    }
    next.finish(previous, 4, 78, g.previous_fresh);
    std::swap(next, previous);
    const auto start = std::chrono::steady_clock::now();
    writer.grid(g, previous, cloud);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    times.push_back(std::chrono::duration<double, std::milli>(elapsed).count());
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::sort(times.begin(), times.end());
  std::cout << "snapshot median_ms=" << times[300] << " p99_ms=" << times[594]
            << " max_ms=" << times.back() << std::endl;
}

int main(int argc, char**) {
  if (argc > 1) {
    benchmark();
    return 0;
  }
  Grid g;
  g.scan_ns = ns;
  g.fusion_ros_ns = ns+5;
  g.fusion_wall_ns = ns+9;
  g.fresh = true;
  g.resolution = 0.1;
  g.inflation_cells = 1;
  g.inflation_m = 0.1;
  g.max_ray_m = 7.5;
  g.laser_xyz = {{0.65, 0.85, 1.05}};
  g.laser_xyzw = {{0, 0, 0, 1}};
  g.point_count = 8;
  Bytes cloud(g.point_count * 12, 0);
  for (unsigned i = 0; i < g.point_count; ++i) {
    const float x = i+1.f;
    std::memcpy(&cloud[i*12], &x, sizeof x);
  }
  Window one, two, three;
  Binding b;
  b.goal = (1ULL << 60) + 5;
  b.trajectory = 41;
  b.fresh = true;
  b.scan_ns = ns;
  b.validation_ros_ns = ns+73;
  b.body_xyz = {{0.55, 0.85, 1.05}};
  b.body_half = {{0.09, 0.02, 0.01}};
  b.body_xyzw = {{0, 0, std::sqrt(0.5), std::sqrt(0.5)}};
  b.anchor_tolerance = b.voxel_half = 0.05;
  b.sample_step_s = 0.01;
  b.inflation_m = g.inflation_m;
  b.inflation_cells = g.inflation_cells;
  const auto advance = [&]() {
    g.scan_ns += 100000000;
    g.fusion_ros_ns += 100000000;
    g.fusion_wall_ns += 100000000;
    g.previous_fresh = true;
  };
  {
    Writer w(".", session, true);
    g.window_lo = g.lo = {{5, 7, 9}};
    g.window_hi = {{7, 9, 11}};
    g.shape = {{3, 3, 3}};
    one.begin(g.lo, g.window_hi);
    one.trace({{6.5, 8.5, 10.5}}, {{1, 0, 0}}, 1, true);
    one.finish(Window(), 1, -1, false);
    w.grid(g, one, cloud);
    w.spline(b);
    advance();
    g.window_lo = g.lo = {{4, 7, 9}};
    g.window_hi = {{6, 9, 11}};
    two.begin(g.lo, g.window_hi);
    two.trace({{5.5, 8.5, 10.5}}, {{-1, 0, 0}}, 1, true);
    two.finish(one, 1, -1, true);
    cloud[0] = 2;
    w.grid(g, two, cloud);
    advance();
    g.window_lo = g.lo = {{4, 8, 10}};
    g.window_hi = {{7, 10, 14}};
    g.shape = {{4, 3, 5}};
    three.begin(g.lo, g.window_hi);
    three.trace({{5.5, 8.5, 10.5}}, {{-1, 0, 0}}, 1, false);
    three.finish(two, 1, -1, true);
    w.grid(g, three, cloud);
  }
  try {
    Writer collision(".", session, true);
    assert(false);
  } catch (const std::runtime_error&) {}
  {
    Writer w(".", session.substr(0, 35) + "3", false);
    w.grid(g, three, cloud);
    advance();
    ++g.point_count;  // invalid snapshot: explicitly lost, never a fake grid
    w.grid(g, three, cloud);
    b.scan_ns = g.scan_ns;
    b.validation_ros_ns = g.fusion_ros_ns+2;
    w.spline(b);
    --g.point_count;
    advance();
    w.grid(g, three, cloud);
  }
}
"""


if __name__ == "__main__":
    unittest.main()
