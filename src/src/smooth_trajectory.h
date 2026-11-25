#pragma once
#include "trajectory.h"

namespace lecture10
{
struct PathKnot
{
  float distance, heading, curvature, speedSquared;  // m, unwrapped rad, 1/m, (m/s)^2
};

struct SmoothPath
{
  const PathKnot *knots;
  unsigned count;
  float boundaries[4]; // distance at the four joins of straight/blend/arc/blend/straight
  float exitBearing;
  float launchAccel = brakingAccel;
  float brakeLimit = brakingAccel;
  float arcCruise = rampedFullRoute.arcSpeed;
};

inline Reference smoothCommand(const SmoothPath &path, State &run, float elapsed,
                               float distance, float speed, float yaw)
{
  if (run.phase <= Complete) return {};
  if (!isfinite(elapsed) || elapsed < 0 || !isfinite(distance) || !isfinite(speed) || !isfinite(yaw))
  {
    run.phase = InvalidInput;
    return {};
  }
  if (elapsed >= deadline)
  {
    run.phase = TimedOut;
    return {};
  }
  if (elapsed < initialRest) return {};
  const auto &last = path.knots[path.count-1];
  if (run.phase == Hold || distance >= last.distance - distanceTolerance)
  {
    if (run.phase != Hold) { run.phase = Hold; run.phaseStart = elapsed; }
    if (elapsed - run.phaseStart >= stopCapture && fabsf(speed) <= 0.02f && fabsf(yaw) <= settledRate)
      run.phase = Complete;
    return {0, 0, path.exitBearing};
  }

  run.phase = Entry;
  const Phase next[] = {EntryBlend, Arc, ExitBlend, Exit};
  for (unsigned i = 0; i < 4 && distance >= path.boundaries[i]; ++i) run.phase = next[i];
  unsigned lo = 0, hi = path.count-1;
  while (hi-lo > 1)
  {
    const unsigned mid = (lo+hi)/2;
    if (path.knots[mid].distance <= distance) lo = mid;
    else hi = mid;
  }
  const auto &a = path.knots[lo], &b = path.knots[hi];
  const float fraction = fmaxf(0, distance-a.distance)/(b.distance-a.distance);
  const float heading = a.heading + fraction*(b.heading-a.heading);
  const float curvature = a.curvature + fraction*(b.curvature-a.curvature);
  const float targetSpeed = sqrtf(fmaxf(0, a.speedSquared + fraction*(b.speedSquared-a.speedSquared)));
  const float v = fminf(targetSpeed, path.launchAccel*(elapsed-initialRest));
  return {v, v*curvature, heading};
}
}
