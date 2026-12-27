#pragma once
#include <cmath>

namespace round2 {
inline constexpr double kAngleLimitDeg = 0.500;
inline constexpr double kAngleLimit = kAngleLimitDeg * (M_PI / 180.0);
constexpr bool stationary(double low, double high) {
  return high >= low && high - low < kAngleLimit;
}
}
