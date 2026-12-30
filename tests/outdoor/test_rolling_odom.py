"""Compile the changed callback and stop guard against small ROS/Eigen type doubles."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


PATCH = Path(__file__).resolve().parents[2] / "external/ego-planner/outdoor-rolling.patch"


class Odometry(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "needs a C++14 compiler")
    def test_invalid_update_revokes_but_cannot_move_the_emergency_anchor(self):
        code = "\n".join(line[1:] for line in PATCH.read_text(encoding="utf8").splitlines()
                         if line.startswith((" ", "+")))
        body = code.split("void EGOReplanFSM::odometryCallback", 1)[1]
        body = body[body.index("{"):body.index("if (have_odom_) odom_wall_")]
        guard = code.split("void EGOReplanFSM::managedStop", 1)[1]
        guard = guard[guard.index("{"):guard.index("have_target_ = false;")]
        source = HARNESS.replace("UPDATE_BODY", body).replace("STOP_GUARD", guard)
        with tempfile.TemporaryDirectory() as tmp:
            program = Path(tmp) / "odom.exe"
            subprocess.run(["g++", "-std=c++14", "-x", "c++", "-", "-o", str(program)],
                           input=source, text=True, check=True)
            subprocess.run([str(program)], check=True)


HARNESS = r"""
#include <cmath>
#include <cassert>
#include <string>
namespace ros {
struct Time {
  double value;
  static Time now() { return {10.}; }
  Time operator-(Time t) const { return {value-t.value}; }
  bool operator<=(Time t) const { return value <= t.value; }
  double toSec() const { return value; }
  bool isZero() const { return value == 0.; }
};
}
namespace Eigen {
struct Vector3d {
  double x,y,z;
  Vector3d(double x=0, double y=0, double z=0): x(x),y(y),z(z) {}
  bool allFinite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};
struct Quaterniond {
  double w,x,y,z;
  Quaterniond(double w=1,double x=0,double y=0,double z=0):w(w),x(x),y(y),z(z){}
  double norm() const { return std::sqrt(w*w+x*x+y*y+z*z); }
  Quaterniond normalized() const { return *this; }
  double toRotationMatrix() const { return 1.; } // identity for the valid samples
};
Vector3d operator*(double, Vector3d v) { return v; }
}
struct Map { bool isInMap(Eigen::Vector3d p) { return std::abs(p.x)<56.; } } grid;
struct Manager { Map *grid_map_=&grid; } manager, *planner_manager_=&manager;
struct Odom {
  struct { struct { Eigen::Vector3d position; Eigen::Quaterniond orientation; } pose; } pose;
  struct { struct { Eigen::Vector3d linear; } twist; } twist;
  struct { std::string frame_id="map"; ros::Time stamp{9.98}; } header;
  std::string child_frame_id="base_link";
};
bool odom_velocity_in_body_=true, managed_=true, rolling_=true;
bool have_odom_=false, have_target_=false;
ros::Time odom_stamp_{0.};
Eigen::Vector3d odom_pos_, odom_vel_;
Eigen::Quaterniond odom_orient_;
int emitted=0;
void callEmergencyStop(Eigen::Vector3d p) {
  assert(p.allFinite() && p.x==1. && p.y==2. && p.z==3.);
  ++emitted;
}
void managedStop(std::string, std::string, bool publish_emergency=true)
STOP_GUARD
  have_target_=false;
}
void update(const Odom *msg)
UPDATE_BODY
}
int main() {
  Odom good;
  good.pose.pose.position={1.,2.,3.};
  good.twist.twist.linear={.2,0.,0.};
  Odom bad=good;
  bad.pose.pose.position.x=NAN;
  have_target_=true;
  update(&bad);
  assert(!have_odom_ && !have_target_ && emitted==0);
  update(&good);
  assert(have_odom_);
  for (int i=0;i<9;++i) {
    have_target_=true;
    bad=good;
    bad.pose.pose.position.x=4.;
    bad.header.stamp={9.99};
    if (i==0) bad.header.stamp={9.0};
    if (i==1) bad.header.stamp={9.97};
    if (i==2) bad.header.stamp={10.01};
    if (i==3) bad.pose.pose.position.z=NAN;
    if (i==4) bad.pose.pose.orientation.w=NAN;
    if (i==5) bad.twist.twist.linear.x=INFINITY;
    if (i==6) bad.header.frame_id="wrong";
    if (i==7) bad.pose.pose.position.x=56.;
    if (i==8) bad.header.stamp=good.header.stamp;
    update(&bad);
    assert(!have_odom_ && !have_target_ && emitted==i+1);
    assert(odom_stamp_.value==9.98 && odom_pos_.x==1. && odom_vel_.x==.2 && odom_orient_.w==1.);
  }
  good.header.stamp={9.99};
  good.pose.pose.position.x=2.;
  update(&good);
  assert(have_odom_ && odom_stamp_.value==9.99 && odom_pos_.x==2.);
}
"""
