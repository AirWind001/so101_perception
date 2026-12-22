// Offline snapshot replay. No serial bus, motor commands or controller actions.
#include "so101_hardware/feetech.hpp"
#include "so101_manipulation/motion.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <thread>

using namespace so101;
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("home_replay");
  const auto log = node->get_logger();
  int rc = 0;
  try {
    const auto file = node->declare_parameter<std::string>("calibration", "");
    const auto cal = load_calibration(file, Pose{});
    // The first four motor identities are verified by load_calibration.
    const Ticks offsets{-1813, -908, -1777, -1551, 575, 632};
    const Ticks lo{710, 846, 839, 799, 0, 2038}, hi{3454, 3273, 3051, 3142, 4095, 3528};
    for (size_t i = 0; i < cal.size(); ++i)
      if (cal[i].offset != offsets[i] || cal[i].min_tick != lo[i] || cal[i].max_tick != hi[i])
        throw std::runtime_error("Recorded ticks belong to a different calibration");
    const auto start = decode(cal, Ticks{2015, 864, 3048, 2861, 2048, 2044});
    Settings settings;
    settings.speed = 0.65;
    settings.home_only = true;
    const auto path = depart_from_rest(start, settings);
    const auto pub = node->create_publisher<sensor_msgs::msg::JointState>("/home_preview/joint_states", 5);
    sensor_msgs::msg::JointState msg;
    msg.name.assign(names.begin(), names.end());
    auto display = [&](const Pose& q) {
      msg.header.stamp = node->now();
      msg.position.assign(q.begin(), q.end());
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(33));
    };
    try {
      check_home_geometry(path);
      RCLCPP_INFO(log, "Recorded path passes the model check only.");
    } catch (const std::exception& e) {
      RCLCPP_WARN(log, "BLOCKED. Diagnostic replay only. %s", e.what());
    }
    const bool once = node->declare_parameter("once", false);
    do {
      RCLCPP_INFO(log, "Simulation only. Recorded sitting pose.");
      for (int i = 0; i < 90 && rclcpp::ok(); ++i) display(start);
      for (const auto& step : path) {
        if (!rclcpp::ok()) break;
        RCLCPP_INFO(log, "Preview %s", step.name.c_str());
        const int frames = std::ceil(30 * step.seconds);
        for (int i = 1; i <= frames && rclcpp::ok(); ++i)
          display(step.sample(step.seconds * i / frames));
        if (step.to == seated) break;
      }
      for (int i = 0; i < 90 && rclcpp::ok(); ++i) display(seated);
    } while (!once && rclcpp::ok());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(log, "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
