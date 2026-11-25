#pragma once
#include <cmath>
#include <lqr_gains.h>

namespace lqr
{
// Past commands serve the LQR command-change cost and any fitted transport delay.
// Store speed and yaw command together, newest sample first.
struct Controller
{
  static_assert(periodUs >= 1000 && periodUs % 1000 == 0, "expected integer 1 ms control ticks");
  float command[2] = {};
  float feedbackState[states] = {}; // rate errors, heading error, then delayed commands
  unsigned ticks = 0;

  void update(float vRef, float yawRef, float headingError, float v, float yaw,
              const float K[2][states] = feedback, const float F[2][2] = feedforward)
  {
    if (ticks != 0) { --ticks; return; }
    ticks = periodUs / 1000 - 1;
    feedbackState[0] = v - vRef;
    feedbackState[1] = yaw - yawRef;
    feedbackState[2] = -std::remainder(headingError, 6.28318530718f);
    for (unsigned output = 0; output < 2; ++output)
    {
      // u = F * reference - K * feedbackState. F includes the steady-state trim.
      float value = F[output][0] * vRef + F[output][1] * yawRef;
      for (unsigned state = 0; state < states; ++state)
        value -= K[output][state] * feedbackState[state];
      command[output] = value;
    }
    for (int j = static_cast<int>(states) - 1; j >= 5; --j)
      feedbackState[j] = feedbackState[j-2];
    if (states >= 5)
    {
      feedbackState[3] = command[0];
      feedbackState[4] = command[1];
    }
  }
};
}
