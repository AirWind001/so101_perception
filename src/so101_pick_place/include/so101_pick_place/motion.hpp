#pragma once
#include "my_moveit_config/joints.hpp"
#include <vector>

namespace so101 {
constexpr double open_jaw = rad(25);
constexpr double contact_jaw = rad(7.26);
constexpr double right = rad(30);
constexpr double travel = 0.045;
constexpr double radius = 0.200;
constexpr double grasp_x = 0.0046;
constexpr double grasp_depth = 0.098;
constexpr double pan_x = 0.0388353;

// SO-101 follower, new-calibration convention. Positive elbow folds back.
// The calibrated closed endpoint is -10 degrees, not zero radians.
inline constexpr Pose seated{0, rad(-90), rad(85), rad(50), 0, rad(-10)};
// Passive reference from three depth views. Never use it as a hardware goal.
inline constexpr Pose passive_rest{rad(-5.274725), rad(-107.79), rad(90.28), rad(76.32),
                                   rad(88.4), rad(-10)};
// Gazebo transitions into the normal planning envelope without twisting the wrist.
inline constexpr Pose folded_entry{passive_rest[0], rad(-99.9), rad(87), rad(68),
                                    passive_rest[4], passive_rest[5]};
inline constexpr Pose ready{0, rad(-60), rad(60), rad(15), 0, open_jaw};

struct Settings {
  double grip = contact_jaw;
  double height_trim = 0;
  double speed = 1;
  bool hover = false;
  bool home_only = false;
};

// One clock and one joint convention for both targets. Distances are metres.
struct Step {
  std::string name;
  double seconds;
  Pose from;
  Pose to;
  double from_height;
  double to_height;
  double rise = 0.0;     // constant-pitch vertical recovery from measured angles
  bool parking = false;  // between the raised waypoint and the seated pose
  bool possible_load = false;
  bool leaving_rest = false;
  Pose sample(double elapsed) const;
};

Pose vertical(double pan, double height, double jaw);
std::vector<Step> plan(const Pose& start, const Settings& settings);
// Only use after verifying this arm's calibration and stationary seated ticks.
std::vector<Step> depart_from_rest(const Pose& start, const Settings& settings);
std::vector<Step> recovery(const Pose& held, const Step& interrupted, double speed);
void check_home_geometry(const std::vector<Step>& path);
}  // namespace so101
