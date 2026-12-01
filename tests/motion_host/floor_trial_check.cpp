#include "floor_trial.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace floortrial;

static void checkProfile(const Profile &p, bool emit, float expectedSpeed, float expectedYaw, unsigned expectedTicks)
{
  assert(p.valid());
  Profile invalid=p;
  invalid.clear=.65f;
  assert(!invalid.valid());
  Run run;
  double x=0,y=0,theta=0,s=0,v=0,w=0;
  unsigned cruiseTicks = 0;
  for (int k=0; k<=18000; ++k)
  {
    const auto ref=run.update(p,k*.001f,s,v,w);
    if (run.result) break;
    if (!emit && run.phase == 31)
    {
      ++cruiseTicks;
      assert(std::abs(ref.velocity-expectedSpeed)<1e-5f && std::abs(ref.yawRate-expectedYaw)<1e-5f);
    }
    if (emit && k%10==0)
      std::printf("%.3f %d %.7f %.7f %.7f %.7f %.7f %.7f\n",k*.001,run.phase,x,y,theta,s,
                  ref.velocity,ref.yawRate);
    assert(std::abs(ref.velocity-v)<=.00102 && std::abs(ref.yawRate-w)<=.00302);
    v=ref.velocity;
    w=ref.yawRate;
    x+=.001*v*std::cos(theta+.0005*w);
    y+=.001*v*std::sin(theta+.0005*w);
    s+=.001*v;
    theta+=.001*w;
  }
  assert(run.result && std::string(run.result)=="completed envelope" && s<p.clear-.3f);
  if (!emit) assert(cruiseTicks >= expectedTicks-2 && cruiseTicks <= expectedTicks+2);
  assert(std::abs(theta-run.heading)<.001f);
  run={};
  run.update(p,.01f,p.clear-.32f,0,0);
  run.update(p,.04f,p.clear,0,0);
  assert(run.result);
  run={};
  run.update(p,.04f,0,0,0);
  assert(run.result);
  run={};
  run.last=.20f;
  run.update(p,.21f,p.clear-.35f,.70f,0);
  assert(run.braking && run.clearanceBrake);
}

// With an argument, emit ideal ground truth at 100 Hz for the Python log/video integration test.
int main(int argc, char **argv)
{
  BiasWindow bias;
  for (uint32_t t=1000; t<1200000; t+=1000) bias.sample(t,-4.4f);
  assert(bias.ready && std::abs(bias.offset+4.4f)<1e-4 && std::abs(bias.residual)<1e-4);
  bias.sample(1200000,0);
  assert(!bias.ready);
  for (uint32_t t=1201000; t<2300000; t+=1000) bias.sample(t,0);
  assert(bias.ready);
  bias.sample(2400000,0);
  assert(!bias.ready);

  if (argc == 1)
  {
    checkProfile(arc70, false, .70f, 1.40f, 1122);
    checkProfile(arc120, false, 1.20f, 2.40f, 655);
    return 0;
  }
  const float radius = std::atof(argv[1]);
  const Shape shape = radius==0 ? Shape::Straight : std::abs(radius)==.5f ? Shape::Arc : Shape::Blend;
  checkProfile({shape,.7f,1.f,1.f,radius,3.f,4.f,.35f}, true, 0, 0, 0);
  return 0;
}
