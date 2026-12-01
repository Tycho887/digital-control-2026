#pragma once
#include "smooth_trajectory.h"

namespace lecture10
{
struct PreviewGuidance
{
  float referenceX = 0, referenceY = 0, lastDistance = 0, lastHeading = 0;

  Reference command(const SmoothPath &path, State &run, float elapsed, float distance,
                    float speed, float yaw, float x, float y, unsigned previewMs,
                    unsigned brakeMs = 0, unsigned exitPreviewMs = 0)
  {
    if (!isfinite(x) || !isfinite(y))
    {
      run.phase = InvalidInput;
      return {};
    }
    auto ref = smoothCommand(path, run, elapsed, distance, speed, yaw);
    const float ds = distance - lastDistance;
    lastDistance = distance;
    if (ref.velocity <= 0) return ref;

    if (run.phase == Exit && brakeMs)
    {
      // Reserve travel during actuator response before applying the braking envelope.
      const float remaining = path.knots[path.count-1].distance - distance;
      const float travel = fmaxf(0, speed) * (brakeMs * .001f);
      ref.velocity = fminf(ref.velocity, sqrtf(2 * path.brakeLimit * fmaxf(0, remaining-travel)));
    }

    // Integrate in the start frame using the unwrapped nominal path heading.
    const float mid = .5f * (lastHeading + ref.heading);
    referenceX += ds * cosf(mid);
    referenceY += ds * sinf(mid);
    lastHeading = ref.heading;
    const float lateral = -(x-referenceX)*sinf(ref.heading) + (y-referenceY)*cosf(ref.heading);
    const float correction = fmaxf(-.25f, fminf(.25f, atanf(lateral/.35f)));
    ref.heading -= correction;

    // Preview yaw only. Current progress owns phase transitions and stopping.
    State future = run;
    const unsigned horizon = run.phase == ExitBlend && exitPreviewMs ? exitPreviewMs : previewMs;
    const float ahead = horizon * .001f;
    ref.yawRate = smoothCommand(path, future, elapsed + ahead, distance + ref.velocity*ahead,
                                speed, yaw).yawRate;
    return ref;
  }
};
}
