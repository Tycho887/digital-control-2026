#pragma once
#include <cmath>
#include <cstdint>
#include "trajectory.h"

namespace floortrial
{
// Two consecutive half-second quiet windows: fit on the first, check on the second.
// A stationary robot may be placed on the floor long after power-up.
struct BiasWindow
{
  uint32_t first = 0, last = 0;
  unsigned count = 0;
  float mean = 0, m2 = 0, previous = 0, offset = 0, residual = 0;
  bool havePrevious = false, ready = false;

  void sample(uint32_t now, float forward)
  {
    if (!std::isfinite(forward)) { *this = {}; return; }
    if (now-last > 20000 || (ready && std::abs(forward-offset) > .8f)) *this = {};
    last = now;
    if (!count) first = now;
    const float delta = forward-mean;
    mean += delta / ++count;
    m2 += delta*(forward-mean);
    if (now-first < 500000) return;
    const bool quiet = count >= 25 && m2/count < .25f*.25f;
    residual = mean-previous;
    ready = quiet && havePrevious && std::abs(residual) < .15f;
    offset = previous;
    previous = mean;
    havePrevious = quiet;
    mean = m2 = 0;
    count = 0;
  }
};

enum class Shape { Straight, Arc, Blend };
struct Profile
{
  Shape shape;
  float speed, accel, brake, radius, yawAccel, clear, stop;
  bool valid() const
  {
    const float stopping = speed*speed/(2*brake);
    return std::isfinite(speed+accel+brake+radius+yawAccel+clear+stop) &&
        speed > 0 && accel > 0 && brake > 0 && yawAccel > 0 && stop > 0 &&
        (shape == Shape::Straight ? radius == 0 : radius != 0 && std::isfinite(speed/radius)) &&
        clear > .30f + std::fmax(stop, stopping) + speed*speed/(2*accel);
  }
};
// Radius is positive for the left-hand arc. Clearance and stopping reserve are metres.
constexpr Profile arc70{Shape::Arc, .70f, .50f, .80f, .50f, 2.50f, 3.00f, .50f};
constexpr Profile arc120{Shape::Arc, 1.20f, .50f, .80f, .50f, 2.50f, 4.00f, 1.20f};
constexpr float deadline = 18;
struct Run
{
  float last = 0, speed = 0, yaw = 0, heading = 0, cruiseStart = -1, quietSince = -1;
  bool braking = false, clearanceBrake = false;
  int phase = 10;
  const char *result = nullptr;

  lecture10::Reference update(const Profile &p, float t, float distance, float measuredV, float measuredYaw)
  {
    if (result) return {};
    if (!std::isfinite(t+distance+measuredV+measuredYaw) || t < last || t-last > .03f)
      result = "aborted: invalid feedback or control interval";
    else if (t >= deadline) result = "aborted: envelope deadline";
    else if (distance >= p.clear-.10f) result = "aborted: clearance exhausted";
    if (result) return {};
    const float dt = t-last;
    last = t;
    if (t < lecture10::initialRest) return {};
    const float peak = std::fmax(speed,std::abs(measuredV));
    const float reserve = std::fmax(p.stop, peak*peak/(2*p.brake));
    if (!braking && distance + reserve + .30f >= p.clear)
      braking = clearanceBrake = true;
    const float cruiseDuration = p.shape == Shape::Arc ? 1.5708f*std::abs(p.radius)/p.speed :
                                 p.shape == Shape::Blend ? std::fmax(.8f, 2*p.speed/(std::abs(p.radius)*p.yawAccel)) : .8f;
    if (cruiseStart >= 0 && t-cruiseStart >= cruiseDuration) braking = true;
    speed = braking ? std::fmax(0.f,speed-p.brake*dt) : std::fmin(p.speed,speed+p.accel*dt);
    if (speed == p.speed && cruiseStart < 0) cruiseStart = t;
    phase = braking ? 32 : speed < p.speed ? 30 : 31;
    float yawTarget = p.shape == Shape::Straight ? 0.f : speed/p.radius;
    if (p.shape == Shape::Blend && (speed < .45f*p.speed ||
        (cruiseStart >= 0 && t-cruiseStart > cruiseDuration*.5f))) yawTarget = 0;
    yaw += std::fmax(-p.yawAccel*dt,std::fmin(p.yawAccel*dt,yawTarget-yaw));
    heading += yaw*dt;
    if (braking && speed == 0 && yaw == 0)
    {
      phase = 2;
      if (std::abs(measuredV) > .02f || std::abs(measuredYaw) > .08f) quietSince = -1;
      else if (quietSince < 0) quietSince = t;
      else if (t-quietSince >= .35f)
        result = clearanceBrake ? "stopped: clearance brake" : "completed envelope";
    }
    return {speed,yaw,heading};
  }
};
}
