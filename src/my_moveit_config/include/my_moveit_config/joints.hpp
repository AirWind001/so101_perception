#pragma once

#include <array>
#include <string>
#include <cmath>
#include <stdexcept>

namespace so101 {
constexpr double pi = 3.141592653589793;
constexpr double rad(double degrees) {
  return degrees * pi / 180.0;
}
constexpr double deg(double radians) {
  return radians * 180.0 / pi;
}
using Pose = std::array<double, 6>;
inline constexpr std::array<const char*, 6> names = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                                                     "wrist_flex",   "wrist_roll",    "gripper"};
inline constexpr Pose lower = {-1.91986, -1.885, -1.69, -1.65806, -2.74385, -0.174533};
inline constexpr Pose upper = {1.91986, 1.74533, 1.69, 1.65806, 2.84121, 1.74533};

inline void validate(const Pose& q) {
  for (size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || q[i] < lower[i] || q[i] > upper[i]) {
      throw std::runtime_error(std::string(names[i]) + " outside SO-101 URDF limits");
    }
  }
}

std::string geometry_error(const Pose& q);
}  // namespace so101
