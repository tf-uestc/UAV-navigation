// Optional Linux-only check. This includes, unchanged, the actual
// production method extracted by test_detour_shift.py. ROS time and the
// installed EGO PolynomialTraj / GlobalTrajData are used without a node.
#include <ros/ros.h>
#include <Eigen/Eigen>
#include <cassert>
#include <iostream>
#include <plan_manage/plan_container.hpp>
#include "outdoor_detour.h"
using namespace std;

namespace ego_planner {
using V = Eigen::Vector3d;
struct EGOPlannerManager {
  struct Parameters { double max_vel_ = .52; } pp_;
  GlobalTrajData global_data_;
  bool planGlobalTrajWaypoints(const V &, const V &, const V &,
                              const vector<V> &, const V &, const V &,
                              GlobalTrajData *candidate = nullptr);
};
#include "method.inc"

void test_candidate() {
  EGOPlannerManager manager;
  auto &current = manager.global_data_;
  V old(2., 2., 1.), old_goal(14.,4.,1.);
  assert(manager.planGlobalTrajWaypoints(old,V::Zero(),V::Zero(),
                                        {old_goal},V::Zero(),V::Zero()));
  current.last_progress_time_ = .33;
  double length = current.global_duration_;
  auto stamp = current.global_start_time_;
  int count = 0, initial_ok = 0, entire_ok = 0;
  for (int sign : {-1,1})
  for (double height : {1.45,.9,2.2})
  for (double vy : {0.,.12,.286})
  for (double ay : {0.,.08,-.14}) {
    V a(0.,0.,1.45), p(2.79,sign*1.702,1.45), end(11.975,0.,height);
    V v(.271,sign*vy,0.), acc(.0,sign*ay,0.);
    V along(1.,0.,(end.z()-p.z())/(end.x()-p.x()));
    V q = p + along.normalized()*std::sqrt(4.-.298*.298)+V(0.,sign*.298,0.);
    GlobalTrajData g;
    assert(manager.planGlobalTrajWaypoints(p,v,acc,{q,end},V::Zero(),V::Zero(),&g));
    ++count;
    assert(g.last_progress_time_ == 0. && g.local_traj_.empty());
    assert(g.global_duration_ > 0. && !g.global_start_time_.isZero());
    assert((g.getPosition(0.)-p).norm() < 1.e-5);
    assert((g.getVelocity(0.)-v).norm() < 1.e-5);
    assert((g.getAcceleration(0.)-acc).norm() < 1.e-5);
    assert((g.getPosition(g.global_duration_)-end).norm() < 1.e-5);
    assert(g.getVelocity(g.global_duration_).norm() < 1.e-5);
    assert(g.getAcceleration(g.global_duration_).norm() < 1.e-5);
    const V axis = (end-a).normalized();
    assert(outdoor_detour::withinLeg(g.getPosition(g.global_duration_),a,end,3.));
    bool good=true, horizon=false;
    double previous=0.;
    for(int j=0; j*.002<g.global_duration_; ++j) {
      const double t=j*.002;
      V x=g.getPosition(t);
      double progress=(x-p).dot(axis);
      assert(x.allFinite() && g.getVelocity(t).allFinite() && g.getAcceleration(t).allFinite());
      good=good && outdoor_detour::withinLeg(x,a,end,3.) && progress>=previous-1.e-6;
      if(!horizon && (x-p).norm()>=2.) {
        horizon=true;
        if(good) ++initial_ok;
      }
      previous=progress;
    }
    if(good && horizon) ++entire_ok;
    assert(good && horizon);
    // An abandoned candidate has no authority over the old reference.
    assert((current.getPosition(0.)-old).norm()<1.e-6 && current.last_progress_time_==.33);
    assert(current.global_start_time_==stamp && current.global_duration_==length);
  }
  cout << "native reference probes=" << count << " through first horizon=" << initial_ok
       << " entire geometry=" << entire_ok << endl;
}
}  // namespace ego_planner

int main() {
  ros::Time::init();
  ego_planner::test_candidate();
}
