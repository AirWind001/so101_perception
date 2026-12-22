#include "so101_manipulation/motion.hpp"
#include <algorithm>

namespace so101 {
void check_home_geometry(const std::vector<Step>& path) {
  for (const auto& step : path) {
    // Bound joint sample spacing to roughly 0.25 degrees for a quintic blend.
    int samples = 1;
    for (size_t i = 0; i < step.to.size(); ++i)
      samples = std::max(samples, int(std::ceil(1.875 * std::abs(deg(step.to[i]-step.from[i])) / .25)));
    for (int i = 0; i <= samples; ++i) {
      auto issue = geometry_error(step.sample(step.seconds * i / samples));
      if (!issue.empty()) throw std::runtime_error(step.name + ": " + issue);
    }
    if (step.to == seated) return;
  }
  throw std::runtime_error("Missing folded home waypoint");
}
}  // namespace so101
