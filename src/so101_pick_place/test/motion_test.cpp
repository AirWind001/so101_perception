#include "so101_pick_place/motion.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace so101;
void require(bool ok, const char* message) {
  if (!ok)
    throw std::runtime_error(message);
}

void check_return(Pose current, const Step& interrupted, double speed, bool repeat) {
  auto jaw = current[5];
  auto path = recovery(current, interrupted, speed);
  for (const auto& step : path) {
    const double dt = step.seconds / 60.0;
    for (int k = 0; k <= 60; ++k) {
      auto q = step.sample(dt * k);
      validate(q);
      for (size_t i = 0; i < 6; ++i) {
        require(std::abs(current[i] - q[i]) <= dt * rad(13), "Recovery jump or excessive speed");
      }
      if (interrupted.possible_load)
        require(std::abs(q[5] - jaw) < 1e-8, "Recovery moved a possibly loaded jaw");
      if (step.rise > 0) {
        require(q[0] == step.from[0], "Panned during lift");
        require(std::abs(q[1] + q[2] + q[3] - step.from[1] - step.from[2] - step.from[3]) < 1e-7,
                "Pitch changed");
      }
      if (repeat && k == 30)
        check_return(q, step, speed, false);
      current = q;
    }
  }
  for (size_t i = 0; i < 5; ++i)
    require(std::abs(current[i] - seated[i]) < 1e-8, "Arm did not sit");
  if (!interrupted.possible_load)
    require(std::abs(current[5] - seated[5]) < 1e-8, "Empty jaw did not close");
}
}  // namespace

int main(int argc, char**) {
  using namespace so101;
  Settings run;
  Settings hover;
  hover.hover = true;
  Settings home;
  home.home_only = true;
  for (auto s : {run, hover, home}) {
    Pose last = s.home_only ? Pose{} : seated;
    bool turned = false;
    for (const auto& step : plan(last, s)) {
      const double dt = step.seconds / 300;
      for (int k = 0; k <= 300; k++) {
        const auto q = step.sample(dt * k);
        validate(q);
        for (size_t i = 0; i < 6; i++)
          require(std::abs(q[i] - last[i]) <= dt * rad(33), "Joint step or speed exceeded");
        if (s.hover && step.name == "close")
          require(std::abs(q[5] - open_jaw) < 1e-8, "Hover closed on target");
        if (step.name == "turn right") {
          require(q[0] >= last[0] - 1e-8, "Wrong pan direction");
          require(std::abs(q[5] - (s.hover ? open_jaw : contact_jaw)) < 1e-8,
                  "Jaw moved during turn");
          if (k == 300)
            turned = std::abs(q[0] - rad(30)) < 1e-8;
        }
        if (k % 50 == 0 && argc == 1)
          check_return(q, step, 0.65, true);
        if (argc > 1 && !s.hover && !s.home_only && k % 10 == 0) {
          std::cout << step.name;
          for (auto a : q) std::cout << " " << a;
          std::cout << "\n";
        }
        last = q;
      }
    }
    require(turned != s.home_only, "Wrong turn");
    for (size_t i = 0; i < 6; ++i) require(std::abs(last[i] - seated[i]) < 1e-8, "Not seated");
  }
  try {
    Settings wrong;
    wrong.height_trim = -0.030;
    plan(Pose{}, wrong);
  } catch (const std::runtime_error&) {
    return 0;
  }
  return 1;
}
