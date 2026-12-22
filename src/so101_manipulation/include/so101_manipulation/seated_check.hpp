#pragma once

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "so101_manipulation/motion.hpp"

namespace so101 {
// Two observed poses. The depth fit shares wrist and jaw offsets across
// frames with identical ticks. Use this interpolation for readout and Gazebo
// only: these two measurements cannot establish a full-range motor gain.
using RestTicks = std::array<int, 6>;
inline constexpr RestTicks rest_ticks{2036, 853, 3092, 2896, 3004, 2038};
inline constexpr RestTicks returned_ticks{2037, 853, 3093, 2859, 2017, 2269};

inline Pose reference_estimate(const RestTicks& ticks) {
  Pose q = passive_rest;
  for (size_t i = 0; i < 6; ++i)
    q[i] += rad((ticks[i] - rest_ticks[i]) * 360.0 / 4095);
  auto interpolate = [&](size_t i, int second, double degrees) {
    const int first = rest_ticks[i];
    // Outside the observed interval retain the nominal encoder scale.
    const int lo = first < second ? first : second;
    const int hi = first > second ? first : second;
    const int bounded = ticks[i] < lo ? lo : ticks[i] > hi ? hi : ticks[i];
    const double fraction = double(bounded - first) / (second - first);
    q[i] = passive_rest[i] + fraction * (rad(degrees) - passive_rest[i]) +
           rad((ticks[i] - bounded) * 360.0 / 4095);
  };
  interpolate(3, 2598, 51.25);
  interpolate(4, 2017, 7.48);
  interpolate(5, 2270, 7.60);
  return q;
}

// A taught resting position is an input reference only, never a motor goal.
// Pan and roll do not define the folded shape. Bound them independently.
inline double start_limit(size_t i, double shape_tolerance) {
  return i == 0 ? 12.0 : i == 4 ? 100.0 : shape_tolerance;
}

inline void require_near(const Pose& q, const Pose& reference, double tolerance) {
  validate(q);
  for (size_t i = 0; i < 5; ++i) {
    const double error = deg(q[i] - ((i == 0 || i == 4) ? seated[i] : reference[i]));
    const double limit = start_limit(i, tolerance);
    if (std::abs(error) > limit)
      throw std::runtime_error(std::string(names[i]) + " differs from seated by " +
                               std::to_string(error) + " deg (limit " +
                               std::to_string(limit) + " deg)");
  }
}

inline void check_start(const Pose& q, const std::string& file) {
  require_near(q, seated, 8);
  bool nominal = true;
  for (size_t i = 0; i < 5; ++i)
    nominal &= std::abs(q[i] - seated[i]) <= rad(start_limit(i, 3));
  if (nominal)
    return;
  if (file.empty() || !std::filesystem::exists(file)) {
    require_near(q, seated, 3);
    return;
  }
  std::ifstream in(file);
  Pose ref{};
  for (auto& angle : ref) {
    if (!(in >> angle))
      throw std::runtime_error("Invalid seated reference " + file);
    angle = rad(angle);
  }
  std::string extra;
  if (in >> extra)
    throw std::runtime_error("Unexpected data in " + file);
  require_near(ref, seated, 8);
  require_near(q, ref, 3);
}

inline void save_start(const Pose& q, const std::string& file) {
  require_near(q, seated, 8);
  if (file.empty())
    throw std::runtime_error("Specify a seated_file for capture");
  const std::filesystem::path path(file);
  if (path.has_parent_path())
    std::filesystem::create_directories(path.parent_path());
  const auto tmp = file + ".tmp";
  std::ofstream out(tmp);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  for (double angle : q)
    out << std::setprecision(17) << deg(angle) << ' ';
  out << '\n';
  out.close();
  std::filesystem::rename(tmp, path);
}
}  // namespace so101
