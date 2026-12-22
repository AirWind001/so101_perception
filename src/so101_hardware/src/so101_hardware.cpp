#include "so101_hardware/feetech_bus.hpp"
#include "so101_hardware/arm_transport.hpp"
#include <cmath>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "pluginlib/class_list_macros.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include <array>
#include <stdexcept>
#include <string>

namespace so101_hardware
{

class SO101Hardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;

  CallbackReturn on_configure(
    const rclcpp_lifecycle::State &) override
  {
    try
    {
      if (info_.joints.size() != joint_names.size())
      {
        throw std::runtime_error(
          "Expected exactly six joints");
      }

      if (info_.hardware_parameters.count("arm_transport")) {
        const auto & params = info_.hardware_parameters;
        for (size_t i = 0; i < joint_names.size(); ++i) {
          const auto & j = info_.joints[i];
          if (j.name != joint_names[i] || j.command_interfaces.size() != (i < 5 ? 1u : 0u) ||
              (i < 5 && j.command_interfaces.front().name != "position") ||
              j.state_interfaces.size() != 2 || j.state_interfaces[0].name != "position" ||
              j.state_interfaces[1].name != "velocity")
            throw std::runtime_error("Expected ordered arm position commands and six position/velocity states");
          pos_[i] = j.name + "/position";
          vel_[i] = j.name + "/velocity";
        }
        arm_ = make_home_transport();
        arm_->open(params.at("port"), params.at("calibration"), params.at("arm_transport"));
        read_arm(0);
        return CallbackReturn::SUCCESS;
      }

      for (const auto & joint : info_.joints)
      {
        if (!joint.command_interfaces.empty())
        {
          throw std::runtime_error(
            "Read-only hardware cannot expose command interfaces");
        }
      }

      const std::string port =
        info_.hardware_parameters.at("port");

      RCLCPP_INFO(
        logger_,
        "Opening %s",
        port.c_str());

      bus_.open_port(port);

      const auto & motors = bus_.motors();

      for (const auto & motor : motors)
      {
        bus_.verify(motor);

        RCLCPP_INFO(
          logger_,
          "Verified ID %d: %s",
          motor.id,
          motor.name);
      }

      update_positions();

      RCLCPP_INFO(
        logger_,
        "All six motors verified. Torque is OFF.");

      return CallbackReturn::SUCCESS;
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(logger_, "%s", e.what());

      close_transport();

      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_activate(
    const rclcpp_lifecycle::State &) override
  {
    try
    {
      if (arm_) {
        arm_->activate();
        read_arm(0);
        for (size_t i = 0; i < 5; ++i) set_command(pos_[i], measured_[i]);
        active_ = true;
        return CallbackReturn::SUCCESS;
      }
      update_positions();

      RCLCPP_INFO(
        logger_,
        "SO-101 read-only mirror activated");

      return CallbackReturn::SUCCESS;
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(logger_, "%s", e.what());

      close_transport();

      return CallbackReturn::ERROR;
    }
  }

  hardware_interface::return_type read(
    const rclcpp::Time &,
    const rclcpp::Duration & period) override
  {
    try
    {
      if (arm_) read_arm(period.seconds());
      else update_positions();

      return hardware_interface::return_type::OK;
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(logger_, "%s", e.what());

      active_ = false;
      return hardware_interface::return_type::ERROR;
    }
  }

  hardware_interface::return_type write(
    const rclcpp::Time &,
    const rclcpp::Duration & period) override
  {
    if (!arm_ || !active_) return hardware_interface::return_type::OK;
    try {
      auto target = measured_;
      for (size_t i = 0; i < 5; ++i) {
        target[i] = get_command<double>(pos_[i]);
        if (!std::isfinite(target[i])) throw std::runtime_error("Nonfinite arm command");
      }
      arm_->send(target, period.seconds());
    } catch (const std::exception & e) {
      active_ = false;
      RCLCPP_ERROR(logger_, "Command stopped: %s. Check torque before handling.", e.what());
      return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
  }

  CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    if (arm_) RCLCPP_WARN(logger_, "Commands stopped. Torque may remain on.");
    else RCLCPP_INFO(logger_, "Mirror deactivated");

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State &) override
  {
    close_transport();

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(
    const rclcpp_lifecycle::State &) override
  {
    close_transport();

    RCLCPP_ERROR(
      logger_,
      "Communication stopped. Serial port closed.");

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State &) override
  {
    close_transport();

    return CallbackReturn::SUCCESS;
  }

private:
  std::unique_ptr<ArmTransport> arm_;
  std::array<std::string, 6> pos_, vel_;
  JointPositions measured_{};
  bool active_ = false;
  void read_arm(double dt) {
    auto next = arm_->read();
    for (size_t i = 0; i < next.size(); ++i) {
      set_state(pos_[i], next[i]);
      set_state(vel_[i], dt > 0 ? (next[i] - measured_[i]) / dt : 0.);
    }
    measured_ = next;
  }
  void close_transport() {
    active_ = false;
    arm_.reset();
    bus_.close_port();
  }
  FeetechBus bus_;

  rclcpp::Logger logger_ =
    rclcpp::get_logger("so101_hardware");

  void update_positions()
  {
    const auto & motors = bus_.motors();

    std::array<double, 6> positions{};

    for (size_t i = 0; i < motors.size(); ++i)
    {
      const auto & motor = motors[i];

      const auto state = bus_.feedback(motor.id);

      if (state.torque != 0)
      {
        throw std::runtime_error(
          std::string("Torque enabled on ") +
          motor.name +
          ". Manual mirroring refused.");
      }

      if (state.status != 0)
      {
        throw std::runtime_error(
          std::string("Motor fault on ") +
          motor.name);
      }

      if (state.temperature >= 60)
      {
        throw std::runtime_error(
          std::string("Temperature limit reached on ") +
          motor.name);
      }

      if (state.position < 0 || state.position > 4095)
      {
        throw std::runtime_error(
          std::string("Invalid encoder position on ") +
          motor.name);
      }

      positions[i] =
        ticks_to_radians(motor, state.position);
    }

    // Only publish a complete set of six valid readings.
    for (size_t i = 0; i < motors.size(); ++i)
    {
      const std::string interface_name =
        std::string(motors[i].name) + "/position";

      set_state(interface_name, positions[i]);
    }
  }
};

}  // namespace so101_hardware

PLUGINLIB_EXPORT_CLASS(
  so101_hardware::SO101Hardware,
  hardware_interface::SystemInterface)
