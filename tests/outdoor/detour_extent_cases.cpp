// The two differently named headers are the original patch and its delivered
// incremental diff, applied to a private copy by test_detour_extent.py.
#define outdoor_detour original_detour
#include "inner_only.h"
#undef outdoor_detour
#include "detour_fixtures.h"
#include <cstring>
#include <functional>
namespace original = ego_planner::original_detour;

detour::Report compare(Run &trial, const std::function<int(V)> &read)
{
  const auto &l = trial.leg;
  original::Leg<V> leg{l.origin,l.goal,l.position,l.velocity,l.acceleration,
                       l.horizon,l.vmax,l.amax,l.resolution,l.emergency};
  V q = trial.q, w = trial.w;
  int n0 = 0, n1 = 0;
  auto old = original::propose(leg,q,w,[&](V x){++n0;return read(x);},seed,[]{return false;});
  auto now = trial.solve([&](V x){++n1;return read(x);});
  assert(old.tested == now.tested - now.outer_tested);
  assert(old.feasible == now.feasible - now.outer_feasible);
  assert(old.lead == now.lead && old.radius == now.radius);
  if (!now.expanded)
  {
    assert(n0 == n1 && old.selected == now.selected && !std::strcmp(old.reason,now.reason));
    assert(now.offset == old.offset && now.clearance == old.clearance);
    assert((q-trial.q).norm() == 0. && (w-trial.w).norm() == 0.);
  }
  else
  {
    assert(!std::strcmp(old.reason,"no_measured_ribbon") && !old.feasible);
    assert(now.lead > leg.horizon && now.outer_radius > old.radius);
    assert(now.inner_reject && now.inner_ms >= 0.);
    if (!now.selected) assert((q-trial.q).norm() == 0. && (w-trial.w).norm() == 0.);
  }
  return now;
}

// Wall wider than the inner radius, a single open shoulder, flat local frame.
int wall(V p) { return p.a > 3.8 && p.a < 4.6 && p.b > -1.35 ? 2 : 1; }

#ifdef NATIVE_PROJECTION
// Compile the exact native global search loop against a straight-line position
// accessor. No mock substitutes a free-space query or an optimizer result.
namespace Eigen { using Vector3d = V; }
#define ROS_ERROR(...) ((void)0)
struct Projection
{
  struct Path {
    double last_progress_time_ = 1./.52, global_duration_ = 9./.52;
    V getPosition(double t) { return {t*.52,0.,1.45}; }
  } global_data_;
  struct Config { double max_vel_ = .52; } pp_;
  const double planning_horizen_ = 2.;
  const bool rolling_ = true;
  V start_pt_, local_target_pt_, end_pt_{9.,0.,1.45};
  bool next()
  {
    auto *planner_manager_ = this;
#include "native_projection.inc"
    return true;
  }
};
#undef ROS_ERROR
void projection(const Run &r)
{
  const auto &l = r.leg;
  double t = detour::duration(l,l.position,l.velocity,r.q,r.w);
  const auto curve = seed(l.position,l.velocity,l.acceleration,r.q,r.w,t);
  for (double stride : {.55,.85,1.20})
  {
    Projection fsm;
    for (int step=0; step<=1000; ++step)
    {
      fsm.start_pt_ = curve.evaluate(t*step/1000.);
      if ((fsm.start_pt_-l.position).norm() >= stride) break;
    }
    const double before = fsm.global_data_.last_progress_time_;
    assert(fsm.next());
    const double now = fsm.global_data_.last_progress_time_;
    assert(now > before && std::abs(now*.52-fsm.start_pt_.a) <= .051);
    assert(fsm.local_target_pt_.a > fsm.start_pt_.a && fsm.local_target_pt_.a < fsm.end_pt_.a);
    assert(fsm.local_target_pt_.a < 3.8); // still before the measured wall
    const double d = (fsm.local_target_pt_-fsm.start_pt_).norm();
    assert(d >= 2. && d <= 2.4);
  }
}
#endif

void boundaries()
{
  Run flight;
  auto first = compare(flight,wall);
  assert(first.selected && first.expanded && first.outer_feasible == 1);
  assert(first.outer_tested == 6 && first.tested == 32 && first.clearance == .2);
  assert(first.offset == -1.6 && std::abs(flight.q.a-2.2) < 1e-8);
#ifdef NATIVE_PROJECTION
  projection(flight);
#endif
  Run clear, occupied, tie, both, truncated, inside, shadow, far, blocked, short_stop, drift;
  assert(!compare(clear,[](V){return 1;}).expanded);
  assert(!compare(occupied,obstruction).expanded);
  auto symmetric = [](V x) { return x.a > 3.8 && x.a < 4.6 && std::abs(x.b) < .35 ? 2 : 1; };
  auto tie0 = compare(tie,symmetric);
  assert(!tie0.selected && !tie0.expanded && tie0.feasible > 0);
  auto tie1 = compare(both,[](V x){return x.a > 3.8 && x.a < 4.6 && std::abs(x.b) < 1.35 ? 2 : 1;});
  assert(tie1.expanded && !tie1.selected && tie1.outer_feasible == 2);
  truncated.q.a = 2.96;
  assert(!compare(truncated,wall).expanded);
  assert(!compare(inside,[](V x){x.a+=1.;return wall(x);}).expanded);
  assert(!compare(shadow,[](V x){return wall(x)==2 ? 0 : 1;}).expanded);
  assert(!compare(far,[](V x){x.a-=1.5;return wall(x);}).expanded);
  assert(!compare(blocked,[](V x){return x.a>8.9 ? 2 : wall(x);}).expanded);
  short_stop.leg.goal.a = 5.3;
  assert(!compare(short_stop,wall).expanded);
  drift.leg.position.b = .04;
  // |offset| alone fits. Actual dy = -1.64 exceeds the 3D reserve bound.
  auto shifted = compare(drift,wall);
  assert(shifted.expanded && !shifted.selected && shifted.outer_tested < first.outer_tested);
  for (int cell : {-1,0,2})
  {
    Run blind, edge, exit, prior;
    assert(!compare(blind,[=](V x){return x.a>1.5 && x.b<-.15 ? cell : wall(x);}).selected);
    assert(!compare(edge,[=](V x){return x.b < -1.75 ? cell : wall(x);}).selected);
    assert(!compare(exit,[=](V x){return x.a>4.65 ? cell : wall(x);}).selected);
    // Already off-axis. A narrow near-side protrusion blocks a reverse cut.
    prior.leg.position.b = -1.79;
    prior.leg.velocity.b = .3;
    auto cut = compare(prior,[=](V x){
      if (x.a > 1.1 && x.a < 1.35 && x.b > -1.58) return cell;
      return wall(x);
    });
    assert(!cut.selected);
  }
  for (double speed : {-.4,-.01})
  {
    Run reverse;
    reverse.leg.velocity.a = speed;
    assert(!compare(reverse,wall).expanded);
  }
  Run lateral, acceleration, reversal, vertical, pitch;
  lateral.leg.velocity.b = .4;
  assert(!compare(lateral,wall).selected);
  acceleration.leg.velocity.b = .09;
  acceleration.leg.acceleration.b = .48; // more than half a voxel into the opposite side
  assert(!compare(acceleration,wall).selected);
  reversal.leg.velocity.a = .01;
  reversal.leg.acceleration.a = -.51;
  assert(!compare(reversal,wall).selected);
  vertical.leg.goal = {1.e-11,1.e-11,2.};
  assert(!compare(vertical,wall).expanded);
  pitch.leg.goal.c = 5.45;
  assert(!compare(pitch,wall).selected);
  // Faults before or after a feasible outer candidate leave both outputs intact.
  Run reference;
  int calls = 0;
  auto ok = detour::propose(reference.leg,reference.q,reference.w,wall,seed,[&](){++calls;return false;});
  assert(ok.selected);
  for (int at : {1,calls-1,calls})
  {
    Run timeout;
    auto fail = timeout.solve(wall,at);
    assert(fail.timed_out && !fail.selected);
    if (at == calls) assert(fail.expanded && fail.outer_feasible > 0);
  }
}

void transforms()
{
  for (int n=0; n<120; ++n)
  {
    const double theta = n * 2.3999632297;
    const V dir(std::cos(theta),std::sin(theta),0.), normal(-dir.b,dir.a,0.);
    const V origin(n%17-8.,n%11-5.,1.35);
    const double slope = (n%5-2)*.045;
    const V along = dir+V(0.,0.,slope);
    for (int sign : {-1,1})
    {
      Run r;
      auto &leg = r.leg;
      leg.origin = origin;
      leg.goal = origin+along*9.;
      leg.position = origin+along;
      leg.velocity = along*.45 + normal*(sign*.02);
      leg.acceleration = along*((n%3-1)*.02) + normal*(sign*.03);
      r.q = origin + along*3.02;
      r.w = along*(.52/along.norm());
      auto now = compare(r,[&](V x){
        return wall({(x-origin).dot(dir), -sign*(x-origin).dot(normal),x.c});
      });
      assert(now.expanded && now.selected && std::abs(now.offset-sign*1.6) < 1e-8);
      assert((r.q-leg.position).dot(dir) >= 1.15 && (r.q-leg.position).norm() <= 2.+1e-8);
      assert((r.q-leg.position).dot(dir) < now.lead);
      assert(std::abs(r.w.dot(normal)) < 1e-8);
    }
  }
}

int main(int argc, char **argv)
{
  if (argc == 1)
  {
    cases();
    boundaries();
    transforms();
  }
  else for (int i=1; i<argc; ++i) replay(argv[i]);
  return 0;
}
