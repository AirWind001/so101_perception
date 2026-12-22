#include "so101_manipulation/motion.hpp"
#include "so101_manipulation/seated_check.hpp"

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
  Pose resting{rad(-0.5), rad(-82.9), rad(89.9), rad(45.7), rad(-0.3), rad(-9)};
  Settings park;
  park.home_only = true;
  const Pose measured{rad(-5.187), rad(-104.44), rad(96.396), rad(76.615), rad(-2.681), rad(10.044)};
  Settings hover_start;
  hover_start.hover = true;
  for (auto start : {measured, reference_estimate(returned_ticks)}) {
    for (auto settings : {park, hover_start, Settings{}}) {
      auto departure = depart_from_rest(start, settings);
      require(departure.size() >= 2 && departure[1].to == seated, "Must visit home first");
      require(!settings.home_only || departure.size() == 2, "Unexpected motion after home");
      if (!settings.home_only) {
        require(departure.size() > 2 && departure[2].from == seated &&
                departure[2].name == "raise to ready", "Skipped the rise after home");
      }
      for (size_t k = 1; k < departure.size(); ++k)
        require(departure[k - 1].to == departure[k].from, "Discontinuous home departure");
      const auto& first = departure.front();
      require(first.from == start && first.to == departure[1].from, "Departure discontinuity");
      Pose last = start;
      const double dt = first.seconds / 100;
      for (int k = 1; k <= 100; ++k) {
        auto q = first.sample(k * dt);
        validate(q);
        for (int j : {0, 4, 5})
          require(q[j] == start[j], "Pan, roll or jaw moved near table");
        require(q[1] >= last[1] && q[2] <= last[2] && q[3] <= last[3], "Reversed departure");
        for (int j : {1, 2, 3})
          require(std::abs(q[j] - last[j]) <= dt * rad(8.001), "Fast departure");
        last = q;
      }
      check_return(first.sample(first.seconds / 2), first, settings.speed, true);
    }
  }
  const auto direct = plan(resting, park);
  require(direct.size() == 1 && direct.front().to == seated, "Home must go directly to seat");
  require(plan(resting, Settings{}).front().to == seated, "Cycle must align at seated home");
  try {
    Step extension{"extension", 1, seated, Pose{}, 0, 0};
    extension.sample(1);
    return 1;
  } catch (const std::runtime_error&) {
  }
  for (double pan : {-10., -5., 0., 10.}) {
    for (double roll : {-95., 0., 84., 95.}) {
      Pose start = folded_entry;
      start[0] = rad(pan);
      start[4] = rad(roll);
      auto path = plan(start, park);
      require(path.size() == 2 && path.back().to == seated, "Rest must finish at home");
      require(path.front().to[0] == start[0] && path.front().to[4] == start[4],
              "Pan or roll moved before clearance");
    }
  }
  bool blocked = false;
  try {
    plan(passive_rest, park);
  } catch (const std::runtime_error&) {
    blocked = true;
  }
  require(blocked, "Passive stop must not become a powered start");
  Settings run;
  Settings hover;
  hover.hover = true;
  Settings home;
  home.home_only = true;
  for (auto s : {run, hover, home}) {
    Pose last = folded_entry;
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
    plan(seated, wrong);
  } catch (const std::runtime_error&) {
    return 0;
  }
  return 1;
}
