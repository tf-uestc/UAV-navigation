"""Compile the effective bounded wait and age guard; no drone or ROS transport."""
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile
import unittest


BASE=Path(__file__).resolve().parents[2]/"external"/"ego-planner"


class WaitGuard(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"),"needs a C++14 compiler")
    def test_clock_sleep_and_revocation(self):
        harness=runpy.run_path(str(Path(__file__).with_name("test_rolling_odom.py")))["HARNESS"]
        lines=(BASE/"outdoor-rolling.patch").read_text().splitlines()
        cpp="\n".join(x[1:] for x in lines if x.startswith((" ","+")))
        fn=cpp.split("void EGOReplanFSM::odometryCallback",1)[1]
        fn=fn[fn.index("{"):fn.index("if (have_odom_) odom_wall_")]
        changes=(BASE/"outdoor-clock-wait.patch").read_text().splitlines()
        before="\n".join(x[1:] for x in changes[4:] if x.startswith((" ","-")))
        after="\n".join(x[1:] for x in changes[4:] if x.startswith((" ","+")))
        self.assertEqual(fn.count(before),1)
        fn=fn.replace(before,after)
        harness=harness.split("void managedStop",1)[0]
        harness=harness.replace("namespace ros {","""
#define ROS_INFO_STREAM(x) do {} while(false)
namespace ros {
double sim=10., steady=0., tick=0., cost=.00025;
int sleeps=0;
bool simulated=true;
struct SteadyTime {
  double t;
  static SteadyTime now() { return {steady}; }
  SteadyTime operator-(SteadyTime b) const {return {t-b.t};}
  double toSec() const {return t;}
};
struct WallDuration {
  WallDuration(double v) { assert(v==.00025); }
  void sleep() { ++sleeps; steady+=cost; sim+=tick; }
};
""")
        harness=harness.replace("static Time now() { return {10.}; }","""
  static Time now() {return {sim};}
  static bool isSimTime() {return simulated;}
  bool operator>(Time b) const {return value>b.value;}
  bool operator>=(Time b) const {return value>=b.value;}
""")
        code=harness+"""
void managedStop(std::string,std::string) {have_target_=false;}
void update(const Odom *msg)
"""+fn+"""
}
int main() {
  for (int i=0; i<10; ++i) {
    ros::sim=10.; ros::sleeps=0; ros::tick=.005; ros::cost=.00025; ros::simulated=true;
    have_target_=true; have_odom_=true; odom_stamp_={9.90}; odom_pos_={1.,2.,3.};
    Odom sample;
    sample.pose.pose.position={4.,2.,3.};
    sample.header.stamp={10.002};
    if(i==1) ros::tick=0.;                   // no new time
    if(i==2) ros::tick=-.0001;               // regression
    if(i==3) ros::cost=.009;                 // late scheduler
    if(i==4) ros::tick=.31;                  // advanced beyond maximum age
    if(i==5) sample.header.stamp={10.03};    // too far ahead
    if(i==6) sample.header.stamp={9.90};     // repeat
    if(i==7) ros::simulated=false;           // no wall-clock detour
    if(i==8) sample.pose.pose.position.x=NAN;// invalid
    if(i==9) sample.header.stamp={9.99};     // already available
    update(&sample);
    assert(ros::sleeps<=31);
    if(i>=5) assert(ros::sleeps==0);
    if(i==0 || i==9) {
      assert(have_target_ && have_odom_ && odom_pos_.x==4.);
      assert(odom_stamp_.value==sample.header.stamp.value && odom_stamp_.value<=ros::sim);
    } else {
      assert(!have_target_ && !have_odom_ && odom_pos_.x==1. && odom_stamp_.value==9.90);
    }
  }
}
"""
        with tempfile.TemporaryDirectory() as folder:
            out=str(Path(folder)/"clock.exe")
            subprocess.run(["g++","-std=c++14","-x","c++","-","-o",out],input=code,text=True,check=True)
            subprocess.run([out],check=True,timeout=4)
