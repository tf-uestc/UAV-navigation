// Test the delivered E2 logic with real closed-form quintic seeds in C++14.
#include "detour_fixtures.h"

Run outward(int sign, double y=1.70, double vy=.285, double height=1.45)
{
  Run r;
  r.leg.goal={17.,0.,height};
  r.leg.position={2.8,sign*y,1.45};
  r.leg.velocity={.271,sign*vy,0.};
  r.q=r.leg.position+V{2.,0.,0.};
  return r;
}

int main()
{
  cases();
  // This is the very same gate that commits a reference in the FSM.
  for (int mode=0; mode<4; ++mode) {
    int current=9, pending=17, tests=0, published=0;
    auto permit=[&](){ ++tests; return mode!=0 && (mode!=2 || tests<2); };
    auto issue=[&](){ ++published; assert(current==9); return mode!=1; };
    const bool done=detour::commitReference(current,pending,permit,issue);
    assert(published==(mode!=0));
    assert(done==(mode==3) && current==(mode==3 ? 17 : 9));
  }
  assert(detour::withinLeg(V{1.,3.,1.},V{},V{3.,0.,3.},3.));
  assert(!detour::withinLeg(V{1.,3.,1.03},V{},V{3.,0.,3.},3.));
  assert(!detour::withinLeg(V{1.,.1,1.},V{},V{},3.));
  V a{0.,0.,1.45}, b{11.975,0.,.9};
  assert(detour::withinLeg(V{11.975000000000019,0.,.9},a,b,3.));
  assert(!detour::withinLeg(b+V{1.e-10,0.,0.},a,b,3.));
  assert(!detour::withinLeg(a-V{1.e-10,0.,0.},a,b,3.));
  detour::Projection<V> projected{{0.,0.,0.},{0.,0.,0.},2.};
  projected.tracking=.20;
  assert(projected.admit(V{1.2,0.,0.},1.));
  assert(!projected.admit(V{1.77,0.,0.},1.12));
  assert(projected.admit(V{1.99,0.,0.},1.18));
  for (int sign : {-1,1}) {
    auto field=[](V p) {
      if (p.a < 4.55 || p.a > 10.8) return 1;
      if (std::abs(p.b)<1.40) return 2;
      if (std::abs(p.b)<1.71) return 0;
      return 1;
    };
    const auto solve=[](Run &r, auto read, const V &anchor, int tick=0) {
      int n=0;
      return detour::propose(r.leg,r.q,r.w,read,seed,[&](){return ++n==tick;},&anchor);
    };
    for (double height : {1.45,2.8,.6}) {
      auto r=outward(sign,1.70,.285,height);
      const V anchor{2.8,0.,1.45};
      auto g=solve(r,field,anchor);
      assert(g.selected && g.shifted && g.parallel && g.shift_feasible);
      assert(g.offset*sign>=1.9 && g.clearance>=.20-1.e-9);
      assert((r.q-r.leg.position).norm()<=2.+1.e-8);
      assert(r.w.dot(V{1,0,0})>0. && r.w.norm()<=r.leg.vmax+1.e-8);
      const auto pass = [&](V x,V u,V a,V q,V w,bool continuation) {
        double duration=detour::duration(r.leg,x,u,q,w);
        auto poly=seed(x,u,a,q,w,duration);
        const int n=std::ceil(duration/.001);
        double trigger=1.e9;
        const V normal{0.,1.,0.};
        for (int k=0;k<=n;++k) {
          double t=duration*k/n;
          const V point=poly.evaluate(t);
          assert(detour::withinLeg(point,r.leg.origin,r.leg.goal,3.));
          for(int j=-2;j<=2;++j) assert(field(point+normal*(j*.1))==1);
          const double move=(point-r.leg.position).norm();
          if(move>=1.20 && t<trigger) trigger=t;
          if(!continuation && t<=trigger+.15) assert(move+.20<1.96);
        }
      };
      pass(r.leg.position,r.leg.velocity,r.leg.acceleration,r.q,r.w,false);
      V end=r.q+V{1.,0.,(height-1.45)/(17.-2.8)}*(g.through_m-r.q.a+2.8);
      pass(r.q,r.w,V{},end,r.w,true);
    }
    auto blocked=outward(sign);
    const V origin{2.8,0.,1.45};
    auto no=solve(blocked,[&](V x){return std::abs(x.b)>1.9 && x.a>4.06 ? 0:field(x);},origin);
    assert(!no.shifted && !no.selected);
    auto wrong=outward(sign);
    assert(!solve(wrong,field,V{2.,0.,3.}).shifted);
    auto prefix=outward(sign);
    prefix.q.a-=.12;
    assert(!solve(prefix,field,origin).shift_tested);
    auto unknown=outward(sign);
    assert(!solve(unknown,[&](V x){return field(x)==2?0:field(x);},origin).shifted);
    // Occupancy on the line at the current height need not intersect
    // the original 3-D task axis. Test both heights on mirrored legs.
    auto displaced=outward(sign);
    displaced.leg.position.c=1.63;
    displaced.q.c=1.63;
    auto height_only=[&](V x){return x.c>1.5?field(x):1;};
    assert(!solve(displaced,height_only,origin).shift_tested);
    auto last=outward(sign);
    last.leg.goal=last.q;
    assert(!solve(last,field,origin).shift_tested);
    auto away=outward(sign);
    away.leg.velocity.a=-.1;
    assert(!solve(away,field,origin).shifted);
    auto turn=outward(sign);
    turn.leg.goal=V{2.8,12.*sign,1.45};
    assert(!solve(turn,field,origin).shifted);
    auto far=outward(sign,3.01,0.);
    assert(!solve(far,field,far.leg.position).shifted);
    // Recenter the native progress anchor three times but leave the task
    // axis and terminal coordinates unchanged throughout the chain.
    double y=2.06;
    for(int i=0;i<3;++i) {
      auto chain=outward(sign,y,0.);
      chain.leg.velocity.a=.42;
      chain.leg.position.a+=1.05*i;
      chain.q.a+=1.05*i;
      const V a=chain.leg.position;
      auto g=solve(chain,field,a);
      assert(g.shifted && g.selected && g.shift_feasible>0);
      assert(sign*g.offset<=3. && sign*g.offset>=y-.1-1.e-6);
      assert((chain.leg.origin-V{0.,0.,1.45}).norm()==0.);
      assert((chain.leg.goal-V{17.,0.,1.45}).norm()==0.);
      y=g.offset*sign;
    }
    auto many=outward(sign);
    int ticks=0;
    auto sample=detour::propose(many.leg,many.q,many.w,field,seed,[&](){++ticks;return false;},&origin);
    assert(sample.shifted && ticks>10);
    auto lost=outward(sign);
    const V old=lost.q;
    auto late=solve(lost,field,origin,ticks-1);
    assert(!late.selected && late.timed_out && (old-lost.q).norm()<1.e-12);
    std::cout<<"direction "<<sign<<" passed, checks "<<ticks<<"\n";
  }
}
