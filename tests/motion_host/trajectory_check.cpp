// Build and run from the project root:
//   c++ -std=c++14 -O2 -Isrc/firmware tests/motion_host/trajectory_check.cpp \
//       -o /tmp/trajectory-check && /tmp/trajectory-check
#include "trajectory.h"

#include <cassert>
#include <cmath>
#include <cstdio>

static bool near(float a, float b, float tolerance)
{
  return std::fabs(a - b) <= tolerance;
}

int main()
{
  TrajectoryConfig c;
  assert(c.valid());
  assert(near(c.duration(), 22.2f, 2e-6f));

  const float outboundEnd = c.initialRest + c.forwardDuration;
  const float turnStart = outboundEnd + c.preTurnSettle;
  const float turnEnd = turnStart + c.turnDuration;
  const float returnStart = turnEnd + c.turnSettle;
  const float returnEnd = returnStart + c.forwardDuration;
  const float finalTurnStart = returnEnd + c.preTurnSettle;
  const float finalTurnEnd = finalTurnStart + c.turnDuration;
  assert(trajectoryCommand(c, 0.0f).phase == 10);
  assert(trajectoryCommand(c, c.initialRest - 0.001f).phase == 10);
  assert(trajectoryCommand(c, c.initialRest).phase == 11);
  assert(trajectoryCommand(c, outboundEnd - 0.001f).phase == 11);
  assert(trajectoryCommand(c, outboundEnd).phase == 15);
  assert(trajectoryCommand(c, turnStart - 0.001f).phase == 15);
  assert(trajectoryCommand(c, turnStart).phase == 12);
  assert(trajectoryCommand(c, turnEnd - 0.001f).phase == 12);
  assert(trajectoryCommand(c, turnEnd).phase == 13);
  assert(trajectoryCommand(c, returnStart - 0.001f).phase == 13);
  assert(trajectoryCommand(c, returnStart).phase == 14);
  assert(trajectoryCommand(c, returnEnd - 0.001f).phase == 14);
  assert(trajectoryCommand(c, returnEnd).phase == 16);
  assert(trajectoryCommand(c, finalTurnStart - 0.001f).phase == 16);
  assert(trajectoryCommand(c, finalTurnStart).phase == 17);
  assert(trajectoryCommand(c, finalTurnEnd - 0.001f).phase == 17);
  assert(trajectoryCommand(c, finalTurnEnd).phase == 2);
  assert(trajectoryCommand(c, c.duration() - 0.001f).phase == 2);
  assert(trajectoryCommand(c, c.duration()).phase == 0);

  // Experiment 4: a 2 m straight, with the final 0.60 s reserved for braking.
  const float cruiseSpeed = 2.0f / 3.7f;
  assert(near(trajectoryCommand(c, c.initialRest).velocity, cruiseSpeed, 1e-6f));
  assert(near(trajectoryCommand(c, 3.60f).velocity, cruiseSpeed, 1e-6f));
  assert(near(trajectoryCommand(c, 3.90f).velocity, cruiseSpeed / 2, 1e-6f));
  assert(near(trajectoryCommand(c, outboundEnd - 0.001f).velocity, cruiseSpeed / 600, 1e-6f));
  assert(trajectoryCommand(c, turnStart).velocity == 0.0f);
  assert(near(trajectoryCommand(c, returnStart).velocity, cruiseSpeed, 1e-6f));
  assert(near(trajectoryCommand(c, returnEnd - 0.30f).velocity, cruiseSpeed / 2, 1e-6f));

  float outbound = 0.0f, inbound = 0.0f;
  float heading = 0.0f, firstTurnAngle = 0.0f, finalTurnAngle = 0.0f;
  float x = 0.0f, y = 0.0f;
  for (unsigned us = 0; us * 1e-6f < c.duration(); us += 1000)
  {
    TrajectoryCommand command = trajectoryCommand(c, us * 1e-6f);
    const float ds = command.velocity * 0.001f;
    if (command.phase == 11) outbound += ds;
    else if (command.phase == 14) inbound += ds;
    else assert(ds == 0.0f);
    if (command.phase == 12) firstTurnAngle += command.yawRate * 0.001f;
    else if (command.phase == 17) finalTurnAngle += command.yawRate * 0.001f;
    else assert(command.yawRate == 0.0f);
    x += ds * std::cos(heading);
    y += ds * std::sin(heading);
    heading += command.yawRate * 0.001f;
  }
  assert(near(outbound, 2.0f, 0.001f));
  assert(near(inbound, 2.0f, 0.001f));
  assert(near(firstTurnAngle, -3.14159265f, 0.001f));
  assert(near(finalTurnAngle, 3.14159265f, 0.001f));
  assert(near(heading, 0.0f, 0.001f));
  assert(std::hypot(x, y) < 0.002f);
  printf("PASS trajectory: legs %.4f / %.4f m, heading %.5f rad, endpoint error %.4f m\n",
         outbound, inbound, heading, std::hypot(x, y));

  c.turnRampTime = 0.5f;
  const float peak = -3.14159265f / 3.5f;
  assert(near(trajectoryCommand(c, turnStart).yawRate, 0.0f, 1e-6f));
  assert(near(trajectoryCommand(c, turnStart + 0.25f).yawRate, peak / 2, 1e-6f));
  assert(near(trajectoryCommand(c, finalTurnStart + 0.25f).yawRate, -peak / 2, 1e-6f));
  assert(near(trajectoryCommand(c, turnStart + 0.5f).yawRate, peak, 1e-6f));
  assert(near(trajectoryCommand(c, turnEnd - 0.5f).yawRate, peak, 1e-6f));
  assert(near(trajectoryCommand(c, turnEnd - 0.25f).yawRate, peak / 2, 1e-6f));
  assert(trajectoryCommand(c, turnEnd).yawRate == 0.0f);

  c.turnRate = -c.turnRate;
  assert(near(trajectoryCommand(c, turnStart + 0.25f).yawRate, -peak / 2, 1e-6f));
  c.turnDuration = 0.5f; // The ramps meet at the midpoint of a short turn.
  assert(near(trajectoryCommand(c, turnStart + 0.25f).yawRate, 2 * c.turnRate, 1e-6f));
  c.turnRampTime = 0.0f;
  assert(trajectoryCommand(c, turnStart).yawRate == c.turnRate);
  assert(trajectoryCommand(c, turnStart + 0.499f).yawRate == c.turnRate);
  c.turnRate = 0.0f;
  assert(!c.valid());
  assert(trajectoryCommand(c, turnStart).phase == 0);

  c = TrajectoryConfig{};
  c.forwardDuration = 0.4f; // Braking can occupy the entire straight.
  assert(near(trajectoryCommand(c, c.initialRest).velocity, 2 * c.forwardSpeed, 1e-6f));
  assert(near(trajectoryCommand(c, c.initialRest + 0.2f).velocity, c.forwardSpeed, 1e-6f));
  c.forwardBrakeTime = 0.0f;
  assert(trajectoryCommand(c, c.initialRest + 0.399f).velocity == c.forwardSpeed);
  c.forwardBrakeTime = -0.1f;
  assert(!c.valid());
  c.forwardBrakeTime = NAN;
  assert(!c.valid());

  c = TrajectoryConfig{};
  c.forwardSpeed = 0.0f;
  assert(!c.valid());
  c = TrajectoryConfig{};
  c.forwardDuration = -1.0f;
  assert(!c.valid());
  c = TrajectoryConfig{};
  c.turnRampTime = -0.5f;
  assert(!c.valid());
  c.turnRampTime = NAN;
  assert(!c.valid());
  c = TrajectoryConfig{};
  c.finalRest = NAN;
  assert(!c.valid());
  c = TrajectoryConfig{};
  c.turnSettle = 0.0f;
  assert(trajectoryCommand(c, turnEnd).phase == 14);
  c.turnSettle = -0.1f;
  assert(!c.valid());
  c = TrajectoryConfig{};
  c.preTurnSettle = 0.0f;
  assert(near(c.duration(), 21.2f, 2e-6f));
  assert(trajectoryCommand(c, outboundEnd).phase == 12);
  c.preTurnSettle = -0.1f;
  assert(!c.valid());
  assert(trajectoryCommand(c, NAN).phase == 0);
  assert(trajectoryCommand(c, -0.001f).phase == 0);

  printf("All trajectory host checks passed.\n");
  return 0;
}
