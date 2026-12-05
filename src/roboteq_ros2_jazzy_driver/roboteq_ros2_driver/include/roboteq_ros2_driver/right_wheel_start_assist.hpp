#pragma once

#include <algorithm>
#include <cmath>

class RightWheelStartAssist
{
public:
  double apply(double duty, double start_duty, double target, double speed,
      double dt, bool telemetry_ok)
  {
    if (std::abs(target) < 1e-6) {
      reset();
      return duty;
    }

    elapsed_ += dt;
    constexpr double wait_seconds = 0.18;
    constexpr double end_seconds = 0.43;
    if (elapsed_ > end_seconds || !telemetry_ok || std::abs(speed) >= 0.008 ||
        std::abs(target) > 0.10 || target * initial_target_ < 0.0) {
      finished_ = true;
    }
    if (initial_target_ == 0.0) {
      initial_target_ = target;
    }
    if (finished_ || elapsed_ < wait_seconds || std::abs(target) < 0.025 ||
        duty * target < 0.0) {
      return duty;
    }
    const double floor = std::clamp(start_duty, 0.0, 60.0);
    return std::copysign(std::max(std::abs(duty), floor), target);
  }

  void reset() { *this = RightWheelStartAssist{}; }

private:
  double elapsed_{0.0};
  double initial_target_{0.0};
  bool finished_{false};
};
