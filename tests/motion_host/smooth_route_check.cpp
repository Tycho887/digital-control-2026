#include "lecture10_score.h"
#include "smooth_route_table.h"
#include "aggressive_route_table.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace lecture10;

void check(const SmoothPath &path)
{
  const auto &last = path.knots[path.count-1];
  assert(path.knots[0].distance == 0 && path.knots[0].heading == 0);
  assert(last.speedSquared == 0 && last.curvature == 0 && std::abs(last.heading-path.exitBearing) < 1e-5);
  for (unsigned i = 1; i < path.count; ++i)
  {
    const auto &a = path.knots[i-1], &b = path.knots[i];
    assert(b.distance > a.distance && a.speedSquared > 0 && b.speedSquared >= 0);
    // A compressed constant-curvature arc can span more than pi between knots.
    float swept = .5f*(a.curvature+b.curvature)*(b.distance-a.distance);
    assert(std::abs(b.heading-a.heading-swept) < .005f);
    float accel = (b.speedSquared-a.speedSquared)/(2*(b.distance-a.distance));
    assert(accel <= path.launchAccel + 1e-4f && -accel <= path.brakeLimit + 1e-4f);
  }
  const float ux = std::cos(path.exitBearing), uy = std::sin(path.exitBearing);
  float goalX = entryDistance + exitDistance*ux, goalY = gap + exitDistance*uy;
  assert(markingError(goalX,goalY,ux,uy) < 1e-6);
  assert(std::abs(markingError(goalX+.04f*ux,goalY+.04f*uy,ux,uy)-.04f) < 1e-5f);

  State run;
  double x = 0, y = 0, heading = 0, distance = 0, speed = 0, yaw = 0;
  const Phase phases[] = {Rest,Entry,EntryBlend,Arc,ExitBlend,Exit,Hold,Complete};
  unsigned phaseIndex = 0;
  for (unsigned tick = 0; tick <= 35000; ++tick)
  {
    Reference r = smoothCommand(path,run,tick*.001f,distance,speed,yaw);
    if (run.phase != phases[phaseIndex])
    {
      assert(phaseIndex+1 < sizeof(phases)/sizeof(*phases));
      assert(run.phase == phases[++phaseIndex]);
    }
    if (run.phase == Complete) break;
    if (run.phase == EntryBlend || run.phase == ExitBlend) assert(r.velocity > 0);
    speed = r.velocity;
    yaw = r.yawRate;
    x += .001*speed*std::cos(heading + .0005*yaw);
    y += .001*speed*std::sin(heading + .0005*yaw);
    distance += .001*speed;
    heading += .001*yaw;
  }
  assert(run.phase == Complete && std::hypot(x-goalX,y-goalY) < .01);
  assert(std::abs(heading-path.exitBearing) < .005);

  run = {};
  smoothCommand(path,run,2,last.distance,0.1,0);
  smoothCommand(path,run,3,last.distance,0.1,0);
  assert(run.phase == Hold);
  smoothCommand(path,run,4,last.distance,0,0);
  assert(run.phase == Complete);
  run = {};
  smoothCommand(path,run,deadline,1,0,0);
  assert(run.phase == TimedOut);
  run = {};
  smoothCommand(path,run,1,NAN,0,0);
  assert(run.phase == InvalidInput);
}

void checkBalancedCircle()
{
  const auto &path = balanced::optimizedPath;
  const float arcStart = path.boundaries[1], arcEnd = path.boundaries[2];
  const float start = arcStart + 1.0f, end = arcEnd - 0.10f;
  assert(std::abs(path.arcCruise - 0.55f) < 1e-6f);
  State run;
  auto checkSpeed = [&](float distance, float expected) {
    auto ref = smoothCommand(path, run, 5.0f, distance, expected, expected/radius);
    assert(run.phase == Arc);
    assert(std::abs(ref.velocity - expected) < 1e-5f);
    assert(std::abs(ref.yawRate - expected/radius) < 1e-5f);
  };
  // At 0.50 m/s² each ramp spans 0.10 m and v² is affine in distance.
  const float halfway = std::sqrt((0.45f*0.45f + 0.55f*0.55f) / 2);
  checkSpeed(arcStart, 0.45f);
  checkSpeed(start, 0.45f);
  checkSpeed(start + 0.05f, halfway);
  checkSpeed(start + 0.10f, 0.55f);
  checkSpeed((start + end) / 2, 0.55f);
  checkSpeed(end - 0.10f, 0.55f);
  checkSpeed(end - 0.05f, halfway);
  checkSpeed(end, 0.45f);
}

int main()
{
  check(optimizedPath);
  check(balanced::optimizedPath);
  checkBalancedCircle();
  check(sprint::optimizedPath);
  std::puts("PASS baseline, balanced and sprint geometry, progress, moving turns, stopping and deadline");
}
