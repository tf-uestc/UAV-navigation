// Exercises the actual EGO guide header with the same closed form quintic.
#include "detour_fixtures.h"

Run setup(int side) {
  Run a;
  a.leg.origin = {0.,0.,1.5};
  a.leg.goal = {14.,0.,1.5};
  a.leg.position = {2.70,side*.52,1.5};
  a.leg.velocity = {.32,side*.58,0.};
  a.leg.acceleration = {-.02,side*.09,0.};
  a.q = {4.68,0.,1.5};
  return a;
}

int main() {
  cases(); // all original non-bending and safety tests
  for (int side : {-1,1}) {
    auto field = [=](V x) {
      if (x.x() > 5.5 && x.x() < 6.95 && std::abs(x.y()) < .86) return 2;
      // The straight continuation is no longer visible behind the object.
      if (x.x() > 6.6 && std::abs(x.y()) < 1.78) return 0;
      return 1;
    };
    Run a=setup(side);
    auto solution=a.solve(field);
    assert(solution.selected && solution.bent && solution.bend_feasible>0);
    assert(solution.offset * side > .5 && solution.exit_slope * side >= .3);
    assert(a.w.y()*side>0. && a.w.x()>0.);
    assert(std::abs(a.w.y()/a.w.x()-solution.exit_slope)<1.e-8);
    assert(std::abs(solution.exit_offset)<=1.5*a.leg.horizon+1e-8);
    assert(std::abs(a.q.y())<std::abs(solution.exit_offset));
    // Rebuild the selected seed independently of the screening loop. A
    // 1.1 m endpoint used to pass despite a return of more than 7 cm.
    double length=detour::duration(a.leg,a.leg.position,a.leg.velocity,a.q,a.w);
    auto curve=seed(a.leg.position,a.leg.velocity,a.leg.acceleration,a.q,a.w,length);
    double peak=side*a.leg.position.y();
    int samples=int(std::ceil(length/.01));
    for(int i=1;i<=samples;++i){
      double offset=side*curve.evaluate(length*i/samples).y();
      peak=std::max(peak,offset);
      assert(offset>=peak-.5*a.leg.resolution-1.e-8);
    }
    assert((a.q-a.leg.position).norm()<=2.+1.e-8 && a.q.x()<a.leg.goal.x());
    // An open ordinary guide retains the original target and axial tangent.
    auto earlier=setup(side);
    auto normal=earlier.solve([](V x) {
        return x.x()>5.5 && x.x()<6.95 && std::abs(x.y())<.86 ? 2 : 1;
    });
    assert(normal.selected && !normal.bent && !normal.bend_tested && earlier.w.y()==0.);
    for (int wall : {-1,0,2}) {
      auto blocked=setup(side);
      auto stopped=blocked.solve([=](V x){
        if (x.x()>6.25 && side*x.y()>1.0) return wall;
        return field(x);
      });
      assert(!stopped.selected && stopped.bend_feasible==0);
    }
    auto thin=setup(side);
    auto border=thin.solve([=](V x) {
      if (x.x()>6.3 && x.x()<6.4 && std::abs(x.y())>1.) return 0;
      return field(x);
    });
    assert(!border.selected);
    auto other=setup(side);
    auto clear=other.solve([=](V x){
      return side*x.y() < -.5 ? 2 : field(x);
    });
    assert(clear.bent && side*clear.offset>0.);
    auto retiring=setup(side);
    // early return would leave too little braking distance
    retiring.leg.goal.a=8.;
    assert(!retiring.solve(field).bent);
    auto reverse=setup(side);
    reverse.leg.velocity.b*=-1.;
    assert(!reverse.solve(field).bend_tested);
    auto heading=setup(side);
    heading.leg.origin=heading.leg.position;
    heading.leg.goal={2.7,side*12.,1.5};
    assert(!heading.solve(field).bend_tested);
    auto past=setup(side);
    past.leg.position.a=7.5;
    past.q.a=9.5;
    assert(!past.solve(field).selected);
    auto blind=setup(side);
    assert(!blind.solve([=](V x){return field(x)==2?0:field(x);}).selected);
    auto small=setup(side);
    small.q.a=4.15;
    assert(!small.solve(field).bend_tested);
    auto uphill=setup(side);
    uphill.leg.goal.c=3.0;
    auto rise=uphill.solve(field);
    assert(rise.bent && uphill.q.z()>1.5 && (uphill.q-uphill.leg.position).norm()<=2.+1.e-8);
    int visits=0;
    auto clocked=setup(side);
    auto full=detour::propose(clocked.leg,clocked.q,clocked.w,field,seed,[&](){++visits;return false;});
    assert(full.bent && visits>20);
    auto late=setup(side);
    auto timed=late.solve(field,visits-1);
    assert(timed.timed_out && !timed.selected && timed.bend_tested>0);
    for (bool strong : {false,true}) {
      auto lateral=setup(side);
      lateral.leg.position.b=side*(strong?1.30:.52);
      lateral.leg.velocity={.05,side*.46,0.};
      lateral.leg.acceleration={-.02,side*(strong?.32:.20),0.};
      lateral.q.a=2.7+std::sqrt(4.-lateral.leg.position.b*lateral.leg.position.b);
      auto checked=lateral.solve([&](V x){
        if (x.x()>5.5 && x.x()<6.95 && std::abs(x.y())<.86) return 2;
        if (x.x()>(strong?6.2:6.6) && std::abs(x.y())<1.78) return 0;
        return 1;
      });
      if (!checked.selected) continue;
      assert(checked.bent);
      const auto &leg=lateral.leg;
      double dur=detour::duration(leg,leg.position,leg.velocity,lateral.q,lateral.w);
      auto check=seed(leg.position,leg.velocity,leg.acceleration,lateral.q,lateral.w,dur);
      double crest=side*leg.position.y();
      int count=int(std::ceil(dur/.01));
      for(int i=1;i<=count;++i){
        double y=side*check.evaluate(dur*i/count).y();
        crest=std::max(crest,y);
        assert(y>=crest-.5*leg.resolution-1.e-8);
      }
    }
  }
}
