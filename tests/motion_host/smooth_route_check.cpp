#include "lecture10_score.h"
#include "smooth_route_table.h"
#include "aggressive_route_table.h"
#include "course_trial_table.h"
#include "preview_guidance.h"
#include "preview_route_table.h"
#include "circle_cruise_route_table.h"
#include "stop_trial_table.h"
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

void checkPreview(unsigned ms)
{
  const auto &path = preview::optimizedPath;
  State state;
  PreviewGuidance guide;
  // On the entry, displacement to the left steers right, bounded to 0.25 rad.
  auto ref = guide.command(path, state, 2, .1f, 1, 0, .1f, .2f, ms);
  assert(std::abs(ref.heading + .25f) < 1e-6f);
  guide = {};
  state = {};
  ref = guide.command(path, state, 2, .1f, 1, 0, .1f, -.035f, ms);
  assert(std::abs(ref.heading - std::atan(.1f)) < 1e-6f);
  // Preview crosses the entry boundary before the current phase advances.
  const float beforeTurn = path.boundaries[0] - .01f;
  ref = guide.command(path, state, 3, beforeTurn, .3f, 0, beforeTurn, 0, ms);
  assert(state.phase == Entry && ref.yawRate < 0);
  const float exit = path.boundaries[3] + .1f;
  guide.lastDistance = exit;
  ref = guide.command(path, state, 6, exit, .5f, 0, guide.referenceX, guide.referenceY+.02f, ms);
  // The plus-pi return wraps the corrected heading across minus-pi.
  assert(ref.heading > exitHeading && std::remainder(ref.heading, 2*M_PI) < 0);
  const float end = path.knots[path.count-1].distance;
  ref = guide.command(path, state, 9, end-.002f, .1f, 0, 0, 0, ms);
  assert(state.phase == Exit && ref.velocity > 0 && ref.yawRate == 0);
  ref = guide.command(path, state, 9.1f, end, 0, 0, 0, 0, ms);
  assert(state.phase == Hold && ref.velocity == 0 && ref.heading == path.exitBearing);
  guide.command(path, state, 10, end, 0, 0, 0, 0, ms);
  assert(state.phase == Complete);
}

void checkLocalCircleTrim(const SmoothPath &path, float cruise)
{
  assert(std::abs(path.arcCruise - cruise) < 1e-6f);
  // Sweep encoder progress through all five moving segments of the actual course.
  State baseRun, trimRun;
  PreviewGuidance base, trim;
  unsigned full = 0, tapered = 0, outside = 0;
  for (float s = 0; s < path.knots[path.count-1].distance; s += .005f)
  {
    auto a = base.command(path, baseRun, 8, s, .8f, 0, 0, 0, 120, 60, 120);
    auto b = trim.command(path, trimRun, 8, s, .8f, 0, 0, 0, 120, 60, 120, true);
    assert(a.velocity == b.velocity && a.heading == b.heading && baseRun.phase == trimRun.phase);
    float degrees = std::abs(base.lastHeading * 180.f / exitHeading - 90.f);
    if (baseRun.phase != Arc || degrees >= 45.f)
    {
      assert(a.yawRate == b.yawRate);
      ++outside;
    }
    else if (degrees <= 15.f)
    {
      assert(std::abs(a.velocity - cruise) < 1e-5f);
      assert(std::abs(a.yawRate - cruise/radius) < 1e-5f && std::abs(b.yawRate - .98f*a.yawRate) < 1e-5f);
      ++full;
    }
    else
    {
      assert(b.yawRate <= a.yawRate && b.yawRate >= .98f*a.yawRate-1e-6f);
      ++tapered;
    }
  }
  assert(outside && full && tapered);
}

int main()
{
  checkLocalCircleTrim(circleCruise::optimizedPath, .75f);
  checkLocalCircleTrim(preview::optimizedPath, .80f);
  check(circleCruise::optimizedPath);
  check(exitTrial::optimizedPath);
  check(accelTrial::optimizedPath);
  const auto &stopPath = preview::optimizedPath;
  const float end = stopPath.knots[stopPath.count-1].distance;
  PreviewGuidance guide;
  State run;
  auto fast = guide.command(stopPath, run, 9, end-.01f, .2f, 0, 0, 0, 120, stopTrialMs, 120);
  assert(fast.velocity == 0 && run.phase == Exit);
  auto slow = guide.command(stopPath, run, 9.01f, end-.01f, 0, 0, 0, 0, 120, stopTrialMs, 120);
  assert(slow.velocity > 0 && run.phase == Exit);
  guide.command(stopPath, run, 9.02f, end, 0, 0, 0, 0, 120, stopTrialMs, 120);
  assert(run.phase == Hold);
  check(preview::optimizedPath);
  checkPreview(80);
  checkPreview(120);
  check(optimizedPath);
  check(balanced::optimizedPath);
  checkBalancedCircle();
  const auto &trial = courseTrial::optimizedPath;
  check(trial);
  assert(std::abs(trial.arcCruise - .95f) < 1e-6f);
  assert(std::abs(trial.exitBearing - exitHeading) < 1e-6f);
  float cruiseLength = 0;
  for (unsigned i = 1; i < trial.count; ++i)
  {
    const auto &a = trial.knots[i-1], &b = trial.knots[i];
    if (a.distance < trial.boundaries[1] || b.distance > trial.boundaries[2]) continue;
    assert(std::abs(a.curvature - 1/radius) < 1e-5f && std::abs(b.curvature - 1/radius) < 1e-5f);
    float accel = (b.speedSquared-a.speedSquared)/(2*(b.distance-a.distance));
    assert(accel <= .5001f && accel >= -.8001f);
    if (std::abs(a.speedSquared - .95f*.95f) < 1e-6f && a.speedSquared == b.speedSquared)
      cruiseLength += b.distance-a.distance;
  }
  assert(cruiseLength > .5f * trial.arcCruise);
  check(sprint::optimizedPath);
  std::puts("PASS baseline, balanced, full-course trial and sprint geometry, progress, moving turns, stopping and deadline");
}
