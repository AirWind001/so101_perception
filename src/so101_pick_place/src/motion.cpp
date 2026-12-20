#include "so101_pick_place/motion.hpp"

#include "so101_pick_place/seated_check.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace so101 {
void validate(const Pose& q) {
  for (size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || q[i] < lower[i] || q[i] > upper[i]) {
      throw std::runtime_error(std::string(names[i]) + " outside SO-101 URDF limits");
    }
  }
}

Pose vertical(double pan, double height, double jaw) {
  // Planar IK from so101_new_calib.urdf with the tool pointing down.
  // The base STL bottom is 2.4 mm below base_link. The jaw origin is
  // 61.1 mm below wrist_flex. Allow 1.5 mm beside the fixed finger on entry.
  const double clearance = jaw == open_jaw ? 0.0015 : 0.0;
  const double x = radius - 0.0303992 - grasp_x - clearance;
  const double z = 0.0125 + height + grasp_depth + 0.0611 - (0.0024 + 0.0624 + 0.0542);
  const double a = std::hypot(0.11257, 0.028);
  const double b = std::hypot(0.1349, 0.0052);
  const double bend = std::acos((x * x + z * z - a * a - b * b) / (2 * a * b));
  const double first = std::atan2(0.11257, 0.028);
  const double second = std::atan2(0.0052, 0.1349);
  const double lift =
      first - std::atan2(z, x) - std::atan2(b * std::sin(bend), a + b * std::cos(bend));
  const double elbow = bend - first + second;
  // shoulder_pan is about world -Z, so a positive pan turns right.
  Pose q{pan, lift, elbow, pi / 2 - lift - elbow, 0.0486795, jaw};
  validate(q);
  return q;
}

// A change in shoulder/elbow angles raises the wrist at constant radius.
// Maintain the pitch, roll and pan, and never command an opening on abort.
namespace {
constexpr double lift_pivot = 0.0024 + 0.0624 + 0.0542;
constexpr double wrist_clear = 0.0125 + travel + grasp_depth + 0.0611;
const double upper_arm = std::hypot(0.11257, 0.028);
const double forearm = std::hypot(0.1349, 0.0052);
const double upper_offset = std::atan2(0.11257, 0.028);
const double lower_offset = std::atan2(0.0052, 0.1349);

double wristHeight(const Pose& q) {
  return lift_pivot + upper_arm * std::sin(upper_offset - q[1]) +
         forearm * std::sin(lower_offset - q[1] - q[2]);
}

double rollHeight(const Pose& q) {
  return wristHeight(q) - 0.0611 * std::sin(q[1] + q[2] + q[3]);
}

Pose raised(const Pose& q, double dz) {
  if (dz <= 0)
    return q;
  const double radius_from_lift =
      upper_arm * std::cos(upper_offset - q[1]) + forearm * std::cos(lower_offset - q[1] - q[2]);
  const double z = wristHeight(q) - lift_pivot + dz;
  const double cosine =
      (radius_from_lift * radius_from_lift + z * z - upper_arm * upper_arm - forearm * forearm) /
      (2 * upper_arm * forearm);
  const double bend = std::acos(cosine);
  Pose result = q;
  result[1] = upper_offset - std::atan2(z, radius_from_lift) -
              std::atan2(forearm * std::sin(bend), upper_arm + forearm * std::cos(bend));
  result[2] = bend - upper_offset + lower_offset;
  result[3] += q[1] + q[2] - result[1] - result[2];
  validate(result);
  return result;
}
}  // namespace

namespace {
Pose clear_rest(const Pose& q) {
  Pose clear = q;
  for (size_t i = 1; i <= 3; ++i)
    clear[i] = seated[i];
  return clear;
}
}  // namespace

std::vector<Step> depart_from_rest(const Pose& start, const Settings& settings) {
  validate(start);
  if (start[1] >= rad(-100) || start[2] < rad(85) || start[3] < rad(60) ||
      start[3] > rad(82) || std::abs(start[0]) > rad(12) || std::abs(start[4]) > rad(100))
    throw std::runtime_error("Outside folded departure window");
  // Reuse settings validation and the exact home-to-task trajectory.
  auto path = plan(seated, settings);
  const Pose clear = clear_rest(start);
  const auto duration = [&](const Pose& a, const Pose& b, double speed) {
    double seconds = 2.4;
    const double rate = rad(std::min(speed, 32.0 * settings.speed));
    for (size_t i = 0; i < a.size(); ++i)
      seconds = std::max(seconds, 1.875 * std::abs(b[i] - a[i]) / rate);
    return seconds;
  };
  path.front() = Step{"center at home", duration(clear, seated, 12), clear, seated,
                      0, 0, 0, true, false};
  path.insert(path.begin(), Step{"leave natural rest", duration(start, clear, 8),
                                 start, clear, 0, 0, 0, true, false, true});
  return path;
}

std::vector<Step> recovery(const Pose& held, const Step& interrupted, double speed) {
  validate(held);
  if (!(speed >= 0.2 && speed <= 1))
    throw std::runtime_error("Invalid recovery speed");
  // Recovery is only called from a monitored in-process stop, never from an
  // arbitrary disconnected pose. The operator checks the path and any payload.
  Pose home = seated;
  if (interrupted.possible_load)
    home[5] = held[5];
  Pose high = ready;
  high[5] = held[5];
  std::vector<Step> result;
  Pose q = held;
  auto add = [&](const std::string& label, Pose end, double rise = 0.0, bool parking = false) {
    double seconds = 0.75;
    const double rate = rad(std::min(12.0, 32.0 * speed));
    for (size_t i = 0; i < 6; i++)
      seconds = std::max(seconds, 1.875 * std::abs(end[i] - q[i]) / rate);
    if (rise > 0)
      seconds = std::max({seconds, 1.875 * rise / 0.018, 1.875 * rise / (0.03 * speed)});
    result.push_back({label, seconds, q, end, 0, 0, rise, parking, interrupted.possible_load});
    q = end;
  };
  // A stop on the first fold must not rotate a low wrist on H, even on a
  // second stop during recovery.
  if (interrupted.leaving_rest) {
    add("recovery clear rest", clear_rest(q), 0, true);
    result.back().leaving_rest = true;
  }
  const double dz = wrist_clear - 0.0611 - rollHeight(q);
  if (!interrupted.parking && dz > 0) {
    if (dz > 0.065 || std::abs(q[1] + q[2] + q[3] - pi / 2) > rad(22))
      throw std::runtime_error("Cannot establish recovery lift from this pose");
    add("recovery lift", raised(q, dz), dz);
  }
  if (!interrupted.parking && std::abs(q[0] - home[0]) > rad(0.1)) {
    Pose turned = q;
    turned[0] = home[0];
    add("recovery pan", turned);
  }
  if (interrupted.parking && (q[1] < rad(-80) ||
                              (std::abs(q[5] - home[5]) < rad(0.15) && q[1] < ready[1]))) {
    add("recovery sit", home, 0, true);
  } else {
    add("recovery ready", high, 0, interrupted.parking);
    if (!interrupted.possible_load) {
      high[5] = home[5];
      add("recovery close empty jaw", high);
    }
    add("recovery sit", home, 0, true);
  }
  for (const auto& step : result) {
    Pose prev = step.from;
    for (int k = 1; k <= 500; k++) {
      const auto sample = step.sample(step.seconds * k / 500);
      validate(sample);
      if (!step.parking && step.rise == 0 && rollHeight(sample) < wrist_clear - 0.0611 - 0.001)
        throw std::runtime_error("Return would lose wrist clearance");
      for (size_t i = 0; i < 6; i++)
        if (std::abs(sample[i] - prev[i]) * 500 / step.seconds > rad(13))
          throw std::runtime_error("Recovery rate exceeds limit");
      prev = sample;
    }
  }
  return result;
}

Pose Step::sample(double elapsed) const {
  const double t = std::clamp(elapsed / seconds, 0.0, 1.0);
  const double f = t * t * t * (10 + t * (-15 + 6 * t));
  Pose q{};
  if (rise > 0) {
    q = raised(from, f * rise);
  } else if (from_height != to_height) {
    q = vertical(from[0], from_height + f * (to_height - from_height), from[5]);
  } else {
    for (size_t i = 0; i < q.size(); ++i)
      q[i] = from[i] + f * (to[i] - from[i]);
  }
  // In this URDF the physical bend is upper_offset - lower_offset + elbow.
  // Stay on the folded side of encoder zero, including during recovery.
  if (q[2] <= 0)
    throw std::runtime_error("Trajectory would extend the elbow too far");
  return q;
}

std::vector<Step> plan(const Pose& start, const Settings& s) {
  const bool resting = start[3] > rad(65);
  require_near(start, resting ? folded_entry : seated, resting ? 1.5 : 8);
  if (!(s.speed >= 0.2 && s.speed <= 1 && std::abs(s.height_trim) <= 0.003 && s.grip >= rad(3) &&
        s.grip <= rad(10))) {
    throw std::runtime_error("Check speed [0.2,1], height trim [+/-3 mm] and grip [3,10 deg]");
  }
  std::vector<Step> path;
  Pose q = start;
  double h = travel;
  bool parking = true;
  bool possible_load = false;
  auto add = [&](const char* name, double duration, Pose end, double next_height = travel) {
    validate(end);
    // A quintic blend peaks at 1.875 times its average speed.
    for (size_t i = 0; i < q.size(); ++i) {
      duration = std::max(duration, 1.875 * std::abs(end[i] - q[i]) / rad(32));
    }
    path.push_back({name, duration / s.speed, q, end, h, next_height, 0, parking, possible_load});
    q = end;
    h = next_height;
  };
  const double down = s.hover ? 0.030 : s.height_trim;
  const double closed = s.hover ? open_jaw : s.grip;
  // The follower can report a small repeatable elbow offset while already
  // holding the folded pose. Avoid a tiny correction and settling timeout.
  // Start the established upward transition from the measured folded state.
  const bool folded_start = !s.home_only && !resting &&
                            std::abs(start[1] - seated[1]) <= rad(8) &&
                            std::abs(start[2] - seated[2]) <= rad(8) &&
                            std::abs(start[3] - seated[3]) <= rad(8);
  // Clear the table without sweeping the pan or twisting a low gripper.
  if (!folded_start && (resting || std::abs(start[4]) > rad(10) ||
                        std::abs(start[0]) > rad(3))) {
    Pose clear = seated;
    clear[0] = start[0];
    clear[4] = start[4];
    clear[5] = start[5];
    add("fold before centering", 3.0, clear);
  }
  if (!folded_start)
    add(s.home_only ? "sit" : "align seated", 2.4, seated);
  if (s.home_only)
    return path;
  Pose high = ready;
  high[5] = folded_start ? start[5] : seated[5];
  add("raise to ready", 4.0, high);
  parking = false;
  add("open at ready", 2.4, ready);
  add("approach", 5.0, vertical(0, travel, open_jaw));
  add("descend", 2.7, vertical(0, down, open_jaw), down);
  possible_load = !s.hover;
  add("close", 1.6, vertical(0, down, closed), down);
  add("grasp dwell", 0.45, q, down);
  add("lift", 2.7, vertical(0, travel, closed));
  add("turn right", 2.5, vertical(right, travel, closed));
  add("lower", 2.7, vertical(right, down, closed), down);
  add("open", 1.5, vertical(right, down, open_jaw), down);
  possible_load = false;
  add("release dwell", 0.4, q, down);
  add("withdraw", 2.7, vertical(right, travel, open_jaw));
  add("turn back", 2.5, vertical(0, travel, open_jaw));
  add("return to ready", 5.0, ready);
  high[5] = folded_start ? start[5] : seated[5];
  add("close empty jaw", 2.4, high);
  parking = true;
  add("sit", 4.0, seated);
  return path;
}
}  // namespace so101