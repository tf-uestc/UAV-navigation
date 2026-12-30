// Compile and exercise the actual header in outdoor-detour.patch without ROS.
#include "outdoor_detour.h"
#include <cassert>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

namespace detour = ego_planner::outdoor_detour;

struct V
{
  double a, b, c;
  V(double x=0., double y=0., double z=0.) : a(x), b(y), c(z) {}
  double x() const { return a; }
  double y() const { return b; }
  double z() const { return c; }
  V operator+(V u) const { return {a+u.a,b+u.b,c+u.c}; }
  V operator-(V u) const { return {a-u.a,b-u.b,c-u.c}; }
  V operator*(double s) const { return {a*s,b*s,c*s}; }
  V operator/(double s) const { return (*this)*(1./s); }
  double dot(V u) const { return a*u.a+b*u.b+c*u.c; }
  double norm() const { return std::sqrt(dot(*this)); }
  bool allFinite() const { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }
};

// Closed form of the same single quintic, with zero terminal acceleration.
struct Quintic
{
  V p, v, a, end, w;
  double duration;
  V evaluate(double t) const
  {
    const double l = duration, u = t/l;
    const double u2 = u*u, u3 = u2*u, u4 = u3*u, u5 = u4*u;
    return p + (end-p)*(10*u3-15*u4+6*u5) + v*(l*(u-6*u3+8*u4-3*u5))
           + a*(l*l*0.5*(u2-3*u3+3*u4-u5)) + w*(l*(-4*u3+7*u4-3*u5));
  }
};
Quintic seed(V p, V v, V a, V q, V w, double t) { return {p,v,a,q,w,t}; }

struct Run
{
  detour::Leg<V> leg{{0.,0.,1.45},{9.,0.,1.45},{1.,0.,1.45},{.45,0.,0.},{},2.,.52,.52,.1,1.5};
  V q{3.,0.,1.45}, w{.52,0.,0.};
  template<class Read> detour::Report solve(Read read, int interrupt=0)
  {
    const V old_q=q, old_w=w, goal=leg.goal;
    int n = 0;
    auto report = detour::propose(leg, q, w, read, seed, [&](){ return ++n == interrupt; });
    if (!report.selected)
      assert((q-old_q).norm() == 0. && (w-old_w).norm() == 0.);
    else
    {
      assert(report.feasible > 0 && !report.timed_out);
      assert((q-leg.position).norm() <= std::min(leg.horizon,(old_q-leg.position).norm())+1e-8);
      assert(w.norm() <= std::min(leg.vmax,old_w.norm())+1e-8);
      assert(report.clearance >= 2.*leg.resolution);
    }
    assert((leg.goal-goal).norm() == 0.);
    return report;
  }
};

int obstruction(V p)
{
  return p.x() > 3.8 && p.x() < 4.6 && p.y() > -.72 && p.y() < .42 ? 2 : 1;
}

void cases()
{
  for (int cell : {-1,0,1})
    assert(Run().solve([=](V){return cell;}).tested == 0);
  Run left, right;
  auto positive = left.solve(obstruction);
  auto negative = right.solve([](V x){return obstruction({x.a,-x.b,x.c});});
  assert(positive.selected && positive.offset > 0. && positive.lead > left.leg.horizon);
  assert(negative.selected && std::abs(negative.offset+positive.offset) < 1e-9);
  assert(std::abs(left.q.a-right.q.a) < 1e-9 && std::abs(left.q.b+right.q.b) < 1e-9);
  auto tie = Run().solve([](V x){return x.a > 3.8 && x.a < 4.6 && std::abs(x.b) < .45 ? 2 : 1;});
  assert(!tie.selected && tie.feasible > 0);
  for (double noise : {-0.012, 0., 0.012})
  {
    Run jitter;
    jitter.leg.position.b = noise;
    jitter.leg.velocity.b = noise;
    auto symmetric = jitter.solve([](V x){
      return x.a > 3.8 && x.a < 4.6 && std::abs(x.b) < .45 ? 2 : 1;
    });
    assert(!symmetric.selected && symmetric.feasible > 0);
  }
  assert(!Run().solve([](V x){return x.a > 3.8 && x.a < 4.6 ? 2 : 1;}).selected);
  for (int cell : {-1,0,2})
  {
    // Map boundary, unseen shadow or second obstacle on the preferred side.
    auto alt = Run().solve([=](V x){return x.b > .4 ? cell : obstruction(x);});
    assert(alt.selected && alt.offset < 0.);
    auto none = Run().solve([=](V x){return std::abs(x.b) > .35 ? cell : obstruction(x);});
    assert(!none.selected && none.tested > 0);
  }
  // A visible centerline with less than two extra free cells on both sides.
  auto narrow = Run().solve([](V x){
    return x.a > 3.8 && x.a < 4.6 && std::abs(std::abs(x.b)-.85) > .16 ? 2 : 1;
  });
  assert(!narrow.selected);
  auto occupied_goal = Run().solve([](V x){return x.a > 8.99 ? 2 : obstruction(x);});
  assert(!occupied_goal.selected);
  auto shadow = Run().solve([](V x){return x.a > 4.6 ? 0 : obstruction(x);});
  assert(!shadow.selected); // continuation after the visible obstacle is hidden
  Run splice;
  splice.leg.acceleration.c = .25;
  assert(!splice.solve([](V x){
    return x.a > 1.14 && x.a < 1.22 && x.c > 1.452 ? 0 : obstruction(x);
  }).selected); // the true initial acceleration enters an unseen voxel
  Run reverse;
  reverse.leg.velocity.a = -.4;
  assert(!reverse.solve(obstruction).selected);
  Run vertical;
  vertical.leg.goal = {1.e-10,0.,3.};
  assert(!vertical.solve(obstruction).selected);
  Run terminal;
  terminal.leg.goal = terminal.q;
  assert(!terminal.solve(obstruction).selected);
  Run stopping;
  stopping.w = V();
  assert(!stopping.solve(obstruction).selected);
  Run short_prefix;
  short_prefix.q.a = 2.21;
  assert(!short_prefix.solve(obstruction).selected);
  Run invalid;
  invalid.leg.acceleration.a = std::numeric_limits<double>::quiet_NaN();
  assert(!invalid.solve(obstruction).selected);
  Run near;
  near.leg.goal.a = 4.0;
  auto merge = [](V x) {
    assert(x.a <= 4.0+1.e-8);
    return x.a > 2.55 && x.a < 2.85 && x.b > -.62 && x.b < .37 ? 2 : 1;
  };
  Run hidden = near;
  assert(near.solve(merge).selected);
  assert(!hidden.solve([&](V x){return x.a > 3.7 && x.a < 3.85 ? 0 : merge(x);}).selected);
  Run moving;
  moving.leg.position.b = -.62;
  moving.leg.velocity.b = -.04;
  auto stable = moving.solve(obstruction);
  assert(stable.selected && stable.offset < 0.);
  moving.q = {3.,0.,1.45};
  auto gone = moving.solve([](V){return 1;});
  assert(!gone.selected && gone.tested == 0);
  moving.leg.origin = moving.leg.position;
  moving.leg.goal = {1.,8.,1.45};
  moving.leg.velocity = {0.,.45,0.};
  moving.q = {1.,1.38,1.45};
  moving.w = {0.,.45,0.};
  auto changed = moving.solve([](V x){return obstruction({x.b+1.62,1.-x.a,x.c});});
  assert(changed.selected && changed.offset > 0. && moving.q.a < 1.);
  // Feed intermediate PVA from a model seed back into the next proposal.
  // This checks continuity of side choices only, not closed-loop flight.
  Run chain;
  int turns = 0;
  for (int i = 0; i < 6; ++i)
  {
    auto &leg = chain.leg;
    const V p = leg.position;
    chain.q = {p.a+std::sqrt(4.-p.b*p.b),0.,1.45};
    chain.w = {.52,0.,0.};
    const auto select = chain.solve(obstruction);
    if (!select.selected)
    {
      assert(p.a >= 4.6 && select.lead < 0.);
      break;
    }
    ++turns;
    assert(select.offset > 0.);
    const double t = detour::duration(leg,p,leg.velocity,chain.q,chain.w);
    const auto curve = seed(p,leg.velocity,leg.acceleration,chain.q,chain.w,t);
    const double dt = .0001;
    leg.position = curve.evaluate(t*.5);
    const V before = curve.evaluate(t*.5-dt), after = curve.evaluate(t*.5+dt);
    leg.velocity = (after-before)/(2.*dt);
    leg.acceleration = (after+before-leg.position*2.)/(dt*dt);
  }
  assert(turns >= 3 && turns < 6);
  for (int stop : {1,32,180})
  {
    auto timeout = Run().solve(obstruction, stop);
    assert(!timeout.selected && timeout.timed_out);
  }
}

// Optional offline replay. A complete bound OGW slice and the original
// boundary PVA are supplied by the test process. No connection to a planner.
void replay(const char *file)
{
  std::ifstream stream(file, std::ios::binary);
  assert(stream);
  int lo[3], shape[3];
  double zero[3];
  for (double &val : zero) stream >> val;
  for (int &val : lo) stream >> val;
  for (int &val : shape) stream >> val;
  Run r;
  auto &l = r.leg;
  for (V *v : {&l.origin,&l.goal,&l.position,&l.velocity,&l.acceleration,&r.q,&r.w})
    stream >> v->a >> v->b >> v->c;
  stream >> l.horizon >> l.vmax >> l.amax >> l.resolution >> l.emergency;
  assert(stream.get() == '\n');
  std::vector<unsigned char> data(shape[0]*shape[1]*shape[2]);
  stream.read(reinterpret_cast<char*>(data.data()), data.size());
  assert(stream);
  auto read = [&](V x) {
    const double xyz[] = {x.a,x.b,x.c};
    int n = 0;
    for (int i=0; i<3; ++i)
    {
      int k = int(std::floor((xyz[i]-zero[i])*(1./l.resolution)))-lo[i];
      if (k < 0 || k >= shape[i]) return -1;
      n = n*shape[i]+k;
    }
    return data[n] & 8 ? 2 : data[n] == 1 ? 1 : 0;
  };
  const auto start = std::chrono::steady_clock::now();
  auto report = r.solve(read);
  const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
  std::cout << std::setprecision(12) << report.reason << " " << report.lead << " "
            << report.tested << " " << report.feasible << " " << report.offset << " "
            << report.clearance << " " << r.q.a << " " << r.q.b << " " << r.q.c
            << " " << ms << "\n";
}

int main(int argc, char **argv)
{
  if (argc == 1) cases();
  else for (int i=1; i<argc; ++i) replay(argv[i]);
}
