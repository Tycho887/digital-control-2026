// Host simulation of the ramped course with the firmware phase gates and controllers.
// The identified plant already includes the wheel PIs. Only their clipping changes
// its commanded input. Fused body rates approximate wheel feedback in this model.
#include "lqr_control.h"
#include "lecture10_score.h"
#include "preview_guidance.h"
#include "balanced280_gains.h"
#include <fstream>
#include <string>
#include "tuning.h"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <vector>

using Rates = std::array<double, 2>;

struct Plant
{
  Rates tau;
  std::array<int, 2> delayMs;
  double dc[2][2];
};

static float limited(float previous, float ref, float gain, float lo, float hi)
{
  return previous + tuning::sampleTime * std::clamp(gain * (ref - previous), lo, hi);
}

static void simulate(const Plant &p, bool useLqr, const float K[2][lqr::states], const float F[2][2],
                     float exitBearing = lecture10::exitHeading, const lecture10::SmoothPath *smooth = nullptr,
                     std::ostream *trace = nullptr, unsigned previewMs = 0, unsigned brakeMs = 0, unsigned exitMs = 0, bool trimCircle = false)
{
  constexpr float dt = tuning::sampleTime;
  constexpr float halfBase = 0.07f, shaftScale = 9.6f / 0.0315f;
  lqr::Controller lqr;
  PIDController heading(tuning::headingCoeffs, tuning::Lim_TU);
  PIDController yaw(tuning::yawRateCoeffs, tuning::Lim_TU);
  PIDController wheels[] = {{tuning::leftWheelCoeffs, tuning::wheelVoltageLimit},
                            {tuning::rightWheelCoeffs, tuning::wheelVoltageLimit}};
  std::vector<Rates> history(1 + std::max(p.delayMs[0], p.delayMs[1]));
  lecture10::State route;
  lecture10::PreviewGuidance guidance;
  Rates y{}, u{};
  double distance = 0, angle = 0, x = 0, posY = 0, peakError = 0;
  float vLimited = 0, yawLimited = 0;
  double speedSquared = 0, yawSquared = 0, pivotOvershoot = 0;
  const float exitCos = cosf(exitBearing), exitSin = sinf(exitBearing);
  unsigned clipped = 0, pivotTicks = 0;
  double minCornerSpeed = 100;
  float peakWheelVoltage = 0;
  double exitTurnPeak = 0, holdEntryV = 0;
  unsigned arcTargetTicks = 0;
  double peakArcSpeed = 0;
  for (unsigned k = 0; ; ++k)
  {
    const float t = k * dt;
    const auto previousPhase = route.phase;
    lecture10::Reference ref;
    if (previewMs)
      ref = guidance.command(*smooth, route, t, distance, y[0], y[1], x, posY, previewMs, brakeMs, exitMs, trimCircle);
    else if (smooth)
      ref = lecture10::smoothCommand(*smooth, route, t, distance, y[0], y[1]);
    else
      ref = lecture10::lecture10TrajectoryCommand(route, t, distance, angle, y[1], lecture10::rampedFullRoute, exitBearing);
    if (route.phase == lecture10::EntryBlend || route.phase == lecture10::ExitBlend)
      minCornerSpeed = std::min(minCornerSpeed, y[0]);
    if (smooth && route.phase == lecture10::Arc)
    {
      peakArcSpeed = std::max(peakArcSpeed, y[0]);
      if (std::abs(ref.velocity - smooth->arcCruise) < 1e-5f) ++arcTargetTicks;
    }
    if (trace && k % 10 == 0)
      *trace << t << ' ' << x << ' ' << posY << ' ' << y[0] << ' ' << y[1] << ' ' << route.phase << '\n';
    peakError = std::max<double>(peakError, lecture10::markingError(x, posY, exitCos, exitSin));
    if (route.phase == lecture10::Hold && previousPhase != lecture10::Hold) holdEntryV = y[0];
    if (route.phase == lecture10::ExitBlend)
      exitTurnPeak = std::max<double>(exitTurnPeak, lecture10::markingError(x, posY, exitCos, exitSin));
    if (route.phase <= lecture10::Complete)
    {
      bool done = route.phase == lecture10::Complete;
      std::cout << "{\"completed\":" << (done ? "true" : "false") << ",\"T_s\":" << t
                << ",\"E_cm\":" << peakError*100 << ",\"score\":";
      if (done) std::cout << t + peakError*100;
      else std::cout << "null";
      std::cout << ",\"finish_along_cm\":" << 100*((x-lecture10::entryDistance)*exitCos+(posY-lecture10::gap)*exitSin-lecture10::exitDistance)
                << ",\"hold_entry_mps\":" << holdEntryV << ",\"exit_turn_peak_cm\":" << 100*exitTurnPeak;
      std::cout << ",\"pivot_time_s\":" << pivotTicks*dt
                << ",\"min_blend_speed_mps\":" << (smooth ? minCornerSpeed : 0)
                << ",\"arc_target_ref_s\":" << arcTargetTicks*dt
                << ",\"peak_arc_speed_mps\":" << peakArcSpeed
                << ",\"endpoint_error_cm\":" << 100*hypot(x-lecture10::entryDistance-lecture10::exitDistance*exitCos,
                                                       posY-lecture10::gap-lecture10::exitDistance*exitSin);
      std::cout << ",\"pivot_overshoot_deg\":" << pivotOvershoot*180/M_PI
                << ",\"v_rmse\":" << sqrt(speedSquared/k) << ",\"yaw_rmse\":" << sqrt(yawSquared/k)
                << ",\"peak_wheel_request_V\":" << peakWheelVoltage
                << ",\"wheel_clip_pct\":" << 100.0*clipped/k << "}";
      return;
    }
    speedSquared += pow(y[0]-ref.velocity, 2);
    yawSquared += pow(y[1]-ref.yawRate, 2);
    if (route.phase == lecture10::Pivot || route.phase == lecture10::ExitPivot)
    {
      ++pivotTicks;
      double target = route.phase == lecture10::Pivot ? -lecture10::pivotAngle : exitBearing;
      pivotOvershoot = std::max(pivotOvershoot, target - angle);
    }
    float error = std::remainder(ref.heading-angle, 2*M_PI);
    if (useLqr)
    {
      lqr.update(ref.velocity, ref.yawRate, error, y[0], y[1], K, F);
      u = {lqr.command[0], lqr.command[1]};
    }
    else
    {
      vLimited = limited(vLimited, ref.velocity, tuning::KpLV, tuning::Lim_VL, tuning::Lim_VU);
      yawLimited = limited(yawLimited, ref.yawRate + heading.ComputeCCDE(error),
                           tuning::KpLT, tuning::Lim_TL, tuning::Lim_TU);
      u = {vLimited, yawLimited + yaw.ComputeCCDE(yawLimited-y[1])};
    }
    Rates appliedWheel{};
    bool saturated = false;
    for (unsigned i = 0; i < 2; ++i)
    {
      const float arm = i == 0 ? -halfBase : halfBase;
      float request = u[0] + arm*u[1];
      float measured = y[0] + arm*y[1];
      float b0 = wheels[i].coefficients().b0;
      float errorShaft = (request - measured)*shaftScale;
      float raw = wheels[i].lastOutput() + wheels[i].coefficients().b1*wheels[i].lastError() + b0*errorShaft;
      float voltage = wheels[i].ComputeCCDE(errorShaft);
      peakWheelVoltage = std::max(peakWheelVoltage, std::abs(voltage));
      appliedWheel[i] = request + (voltage-raw)/(b0*shaftScale);
      saturated |= std::abs(voltage) >= .99f*tuning::wheelVoltageLimit;
    }
    clipped += saturated;
    history[k % history.size()] = {(appliedWheel[0]+appliedWheel[1])/2,
                                    (appliedWheel[1]-appliedWheel[0])/(2*halfBase)};
    Rates before = y;
    for (unsigned i = 0; i < 2; ++i)
    {
      const Rates &past = history[(k + history.size() - p.delayMs[i]) % history.size()];
      double steady = p.dc[i][0]*past[0] + p.dc[i][1]*past[1];
      y[i] += (steady-y[i]) * -std::expm1(-dt/p.tau[i]);
    }
    double ds = .5*dt*(before[0]+y[0]), dtheta = .5*dt*(before[1]+y[1]);
    distance += ds;
    x += ds*cos(angle + .5*dtheta);
    posY += ds*sin(angle + .5*dtheta);
    angle += dtheta;
  }
}

int main(int argc, char **argv)
{
  if (argc < 9 || argc > 11) return 2;
  Plant p{{atof(argv[1]), atof(argv[2])}, {10*atoi(argv[3]), 10*atoi(argv[4])},
          {{atof(argv[5]), atof(argv[6])}, {atof(argv[7]), atof(argv[8])}}};
  float K[2][lqr::states], F[2][2];
  for (auto &row : K) for (float &k : row) if (!(std::cin >> k)) return 2;
  for (auto &row : F) for (float &f : row) if (!(std::cin >> f)) return 2;
  if (argc >= 10)
  {
    // Python sends one candidate per invocation, evaluated with the embedded interpolator.
    float bearing;
    unsigned count;
    if (!(std::cin >> bearing >> count)) return 2;
    std::vector<lecture10::PathKnot> points(count);
    lecture10::SmoothPath path{points.data(), count, {}, bearing};
    if (!(std::cin >> path.launchAccel >> path.brakeLimit >> path.arcCruise)) return 2;
    for (float &d : path.boundaries) if (!(std::cin >> d)) return 2;
    for (auto &pt : points)
      if (!(std::cin >> pt.distance >> pt.heading >> pt.curvature >> pt.speedSquared)) return 2;
    std::ofstream trace;
    if (argc == 11) { trace.open(argv[10]); if (!trace) return 2; }
    const std::string mode = argv[9];
    unsigned previewMs = mode == "preview120" ? 120 : mode == "preview80" ? 80 : 0;
    unsigned brakeMs = 0, exitMs = 0;
    const bool trimCircle = mode == "circleTrim";
    if (mode == "tuned" || trimCircle)
    {
      if (!(std::cin >> brakeMs >> exitMs)) return 2;
      previewMs = 120;
    }
    bool smooth = mode == "smooth" || previewMs;

    if ((smooth && count < 2) || (!smooth && std::string(argv[9]) != "pivot")) return 2;
    simulate(p, true, previewMs ? lqr::balanced280::feedback : K,
             previewMs ? lqr::balanced280::feedforward : F, bearing, smooth ? &path : nullptr,
             argc == 11 ? &trace : nullptr, previewMs, brakeMs, exitMs, trimCircle);
    return 0;
  }
  std::cout << "{\"pid\":";
  simulate(p, false, K, F);
  std::cout << ",\"lqr\":";
  simulate(p, true, K, F);
  std::cout << "}\n";
}
