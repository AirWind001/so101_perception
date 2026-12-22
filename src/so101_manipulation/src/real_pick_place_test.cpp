#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "so101_hardware/feetech.hpp"
#include "so101_manipulation/motion.hpp"

namespace {
using namespace std::chrono_literals;
using namespace so101;

std::string find_calibration() {
  const auto home = std::getenv("HOME");
  if (!home)
    throw std::runtime_error("HOME is not set");
  const std::string root = std::string(home) + "/.cache/huggingface/lerobot/calibration/robots/";
  std::vector<std::string> files;
  for (const auto& folder : {"so101_follower", "so_follower"}) {
    const auto path = root + folder;
    if (!std::filesystem::exists(path))
      continue;
    for (const auto& item : std::filesystem::directory_iterator(path)) {
      if (item.path().extension() == ".json")
        files.push_back(item.path().string());
    }
  }
  if (files.size() != 1)
    throw std::runtime_error("Set calibration:=/path/to/follower.json when discovery is ambiguous");
  return files.front();
}

std::vector<Step> make_path(const Pose& start, double speed) {
  Settings settings;
  settings.speed = speed;
  auto task = plan(seated, settings);
  std::vector<Step> path;
  double seconds = 2.0;
  for (size_t i = 0; i < start.size(); ++i)
    seconds = std::max(seconds, 1.875 * std::abs(seated[i] - start[i]) / rad(8));
  path.push_back({"move to home", seconds, start, seated, travel, travel, 0, true, false});
  path.insert(path.end(), task.begin(), task.end());
  return path;
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("real_pick_place_test");
    const auto calibration_path =
        node->declare_parameter<std::string>("calibration", "");
    const auto port = node->declare_parameter<std::string>("port", "/dev/ttyACM0");
    const double speed = node->declare_parameter<double>("speed", 0.2);
    if (!(speed >= 0.2 && speed <= 1.0))
      throw std::runtime_error("speed must be between 0.2 and 1.0");

    Pose trim{};
    const auto cal = load_calibration(calibration_path.empty() ? find_calibration()
                                                               : calibration_path,
                                      trim);
    Bus bus(port);
    bus.inspect(cal);
    const auto initial = bus.feedback(cal);
    const auto measured = decode(cal, initial);
    validate(measured);
    const auto path = make_path(measured, speed);
    check_home_geometry(path);

    // Check every programmed point against calibrated motor limits before torque.
    for (const auto& step : path)
      for (int i = 0; i <= 200; ++i)
        (void)encode(cal, step.sample(step.seconds * i / 200.0));

    RCLCPP_WARN(node->get_logger(),
                "Starting simple pick/place test. It does not check a sitting pose. "
                "Empty jaws and clear workspace are required. Ctrl-C stops new goals.");
    for (int i = 3; i > 0; --i) {
      if (!rclcpp::ok())
        return 0;
      RCLCPP_WARN(node->get_logger(), "Torque enable in %d", i);
      std::this_thread::sleep_for(1s);
    }

    if (bus.feedback(cal) != initial)
      throw std::runtime_error("Arm changed during countdown");
    bus.arm(cal, initial);
    Pose goal = measured;
    for (const auto& step : path) {
      RCLCPP_INFO(node->get_logger(), "Executing %s", step.name.c_str());
      auto previous = std::chrono::steady_clock::now();
      double elapsed = 0;
      while (elapsed < step.seconds && rclcpp::ok()) {
        auto now = std::chrono::steady_clock::now();
        elapsed = std::min(step.seconds,
                           elapsed + std::min(0.05,
                             std::chrono::duration<double>(now - previous).count()));
        previous = now;
        goal = step.sample(elapsed);
        bus.command(encode(cal, goal));
        std::this_thread::sleep_for(40ms);
      }
      if (!rclcpp::ok())
        break;
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (rclcpp::ok()) {
        const auto actual = decode(cal, bus.feedback(cal));
        bool settled = true;
        for (size_t i = 0; i < actual.size(); ++i)
          if (std::abs(actual[i] - goal[i]) > rad(3.0))
            settled = false;
        if (settled)
          break;
        if (std::chrono::steady_clock::now() > deadline)
          throw std::runtime_error(std::string("Did not reach ") + step.name);
        std::this_thread::sleep_for(50ms);
      }
    }
    if (rclcpp::ok())
      RCLCPP_INFO(node->get_logger(), "Test trajectory finished at home. Torque remains on.");
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("real_pick_place_test"), "%s. Torque may remain on.",
                 e.what());
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 1;
  }
}
