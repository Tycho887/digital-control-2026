#pragma once
#include "trajectory.h"

namespace lecture10
{
// Project onto the marked exit segment, with its unit direction in the starting frame.
inline float markingError(float x, float y, float exitCos = -1.0f, float exitSin = 0.0f)
{
  const float halfGap = gap * 0.5f;
  const float offset = sqrtf(radius * radius - halfGap * halfGap);
  const float dx = x - (entryDistance + offset);
  const float dy = y - halfGap;
  const float entryDx = x - fmaxf(0, fminf(x, entryDistance));
  const float ex = x - entryDistance, ey = y - gap;
  const float along = fmaxf(0, fminf(exitDistance, ex * exitCos + ey * exitSin));
  const float nearStraight = fminf(hypotf(entryDx, y), hypotf(ex - along * exitCos, ey - along * exitSin));
  if (dx < 0 && fabsf(dy) * offset < -dx * halfGap) return nearStraight;
  return fminf(nearStraight, fabsf(hypotf(dx, dy) - radius));
}
}
