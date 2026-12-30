// Deterministic development sweeps against the compiled production guide.
#include "detour_fixtures.h"

Run offset_pose(int sign, double y, double vy)
{
  Run r;
  r.leg.goal={12.,0.,1.45};
  r.leg.position={3.,sign*y,1.45};
  r.leg.velocity={.44,sign*vy,0.};
  r.q={3.+std::sqrt(4.-y*y),0.,1.45};
  return r;
}

int main()
{
  cases();
  assert(!detour::earlier(.54,1.98,2.));
  assert(!detour::earlier(.91,1.42,2.));
  assert(detour::earlier(.55,1.70,2.));
  detour::Projection<V> projected{{0.,1.7,1.45},{0.,0.,1.45},2.};
  assert(projected.admit(V{.55,1.80,1.45},1.));
  assert(!projected.admit(V{.80,1.84,1.45},1.06));
  assert(projected.admit(V{1.7,1.6,1.45},1.5));
  for (int sign : {-1,1}) {
    auto field=[](V x) {
      return x.a>4.4 && x.a<5.85 && std::abs(x.b)<1.12 ? 2 : 1;
    };
    auto r=offset_pose(sign,1.46,-.06);
    auto g=r.solve(field);
    assert(g.selected && g.parallel && g.expanded && g.parallel_feasible);
    assert(g.offset*sign>=g.pin_min && g.offset*sign<=1.8+1e-8);
    assert(r.w.b==0. && r.w.a>0. && g.through_m>2.85);
    auto stale=offset_pose(sign,1.46,-.06);
    const V wrong_anchor={2.72,0.,3.};
    auto reject=detour::propose(stale.leg,stale.q,stale.w,field,seed,
                                [](){return false;},&wrong_anchor);
    assert(!reject.parallel && reject.parallel_tested && !reject.parallel_feasible);
    assert(!offset_pose(sign,1.46,-.06).solve([](V){return 1;}).selected);
    assert(!offset_pose(sign,1.46,-.06).solve([&](V x){return field(x)==2?0:1;}).selected);
    auto blocked=[&](V x){return x.a>4.25 && sign*x.b>1.1 ? 0 : field(x);};
    assert(!offset_pose(sign,1.46,-.06).solve(blocked).selected);
    auto ending=offset_pose(sign,1.46,-.06);
    ending.leg.goal.a=5.95;
    assert(!ending.solve(field).parallel_tested);
    auto reverse=offset_pose(sign,1.46,-.06);
    reverse.leg.velocity.a=-.25;
    assert(!reverse.solve(field).parallel_tested);
    auto sudden=offset_pose(sign,1.46,-.58);
    assert(!sudden.solve(field).parallel_tested);
    auto short_prefix=offset_pose(sign,1.46,-.06);
    short_prefix.q.a=3.7;
    assert(!short_prefix.solve(field).parallel_tested);
    auto changed=offset_pose(sign,1.46,-.06);
    changed.leg.goal={3.,sign*9.,1.45};
    assert(!changed.solve(field).parallel_tested);
    int calls=0;
    auto a=offset_pose(sign,1.46,-.06);
    auto b=detour::propose(a.leg,a.q,a.w,field,seed,[&](){++calls;return false;});
    assert(b.parallel && calls>25);
    auto timeout=offset_pose(sign,1.46,-.06).solve(field,calls-1);
    assert(!timeout.selected && timeout.timed_out);
    int accepted=0,tried=0;
    for (int yi=6;yi<=18;++yi)
      for (int vi=-4;vi<=6;++vi)
        for (int xi : {1,3,5}) {
          Run t=offset_pose(sign,yi*.1,vi*.1);
          t.leg.velocity.a=xi*.1;
          auto check=t.solve(field);
          ++tried;
          if (!check.parallel) continue;
          assert(check.selected && check.parallel_tested && check.feasible);
          ++accepted;
          double length=detour::duration(t.leg,t.leg.position,t.leg.velocity,t.q,t.w);
          auto poly=seed(t.leg.position,t.leg.velocity,t.leg.acceleration,t.q,t.w,length);
          double peak=yi*.1, prev=t.leg.position.x();
          const int n=std::ceil(length/.01);
          for (int i=0;i<=n;++i) {
            V z=poly.evaluate(length*i/n);
            assert(z.x()>=prev-1e-8);
            prev=z.x();
            double s=z.y()*sign;
            assert(s>=check.side_floor-1e-8 && s<=check.side_limit+1e-8);
            peak=std::max(peak,s);
            assert(s>=peak-(yi*.1-check.side_floor)-1e-8);
            for (int j=-2;j<=2;++j) assert(field(z+V{0.,j*.1,0.})==1);
          }
        }
    assert(accepted>0);
    std::cout<<"mirror "<<sign<<" total "<<tried<<" parallel "<<accepted<<"\n";
  }
}
