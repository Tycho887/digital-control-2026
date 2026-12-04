#pragma once
#include <cmath>
#include <cstdint>

namespace floortrial
{
// Compare independent sensors over common time windows. Windowing wheel counts
// avoids a noisy double difference of individual encoder ticks.
struct SlipScreen
{
  static constexpr uint32_t windowUs = 100000;
  static constexpr float accelLimit = .60f, yawLimit = .25f;
  unsigned windows = 0, gaps = 0, accelStreak = 0, yawStreak = 0;
  float covered = 0, peakAccel = 0, peakYaw = 0, firstAccel = -1, firstYaw = -1;

  void sample(uint32_t us, float distance, float wheelAngle, float accel, float gyro, bool valid)
  {
    if (!valid || !std::isfinite(distance+wheelAngle+accel+gyro) ||
        (seeded && (us-lastUs > 10000 || us == lastUs)))
    {
      if (seeded) ++gaps;
      seeded = haveSpeed = false;
      accelStreak = yawStreak = 0;
      return;
    }
    if (!seeded)
    {
      seeded = true;
      beginUs = lastUs = us;
      beginDistance = distance;
      beginAngle = wheelAngle;
      gyroIntegral = accelIntegral = 0;
      lastAccel = accel;
      lastGyro = gyro;
      return;
    }
    const float dt = (us-lastUs)*1.e-6f;
    gyroIntegral += .5f*(lastGyro+gyro)*dt;
    accelIntegral += .5f*(lastAccel+accel)*dt;
    lastUs = us;
    lastGyro = gyro;
    lastAccel = accel;
    if (us-beginUs < windowUs) return;
    const float span = (us-beginUs)*1.e-6f;
    const float speed = (distance-beginDistance)/span;
    const float meanAccel = accelIntegral/span;
    const float yawError = std::abs((wheelAngle-beginAngle-gyroIntegral)/span);
    peakYaw = std::fmax(peakYaw,yawError);
    yawStreak = yawError > yawLimit ? yawStreak+1 : 0;
    if (yawStreak == 2 && firstYaw < 0) firstYaw = us*1.e-6f;
    if (haveSpeed)
    {
      // The wheel speeds are averages centered in adjacent windows.
      const float accelError = std::abs(2*(speed-prevSpeed)/(span+prevSpan)
                                       - .5f*(meanAccel+prevMeanAccel));
      peakAccel = std::fmax(peakAccel,accelError);
      accelStreak = accelError > accelLimit ? accelStreak+1 : 0;
      if (accelStreak == 2 && firstAccel < 0) firstAccel = us*1.e-6f;
      covered += span;
    }
    ++windows;
    haveSpeed = true;
    prevSpeed = speed;
    prevMeanAccel = meanAccel;
    prevSpan = span;
    beginUs = us;
    beginDistance = distance;
    beginAngle = wheelAngle;
    gyroIntegral = accelIntegral = 0;
  }

private:
  bool seeded = false, haveSpeed = false;
  uint32_t beginUs = 0, lastUs = 0;
  float beginDistance = 0, beginAngle = 0, lastAccel = 0, lastGyro = 0;
  float gyroIntegral = 0, accelIntegral = 0, prevSpeed = 0, prevSpan = 0, prevMeanAccel = 0;
};
}
