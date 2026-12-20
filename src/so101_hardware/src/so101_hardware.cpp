#include "so101_hardware/feetech_bus.hpp"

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
      if (info_.joints.size() != motors.size())
      {
        throw std::runtime_error(
          "Expected exactly six joints");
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

      bus_.close_port();

      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_activate(
    const rclcpp_lifecycle::State &) override
  {
    try
    {
      update_positions();

      RCLCPP_INFO(
        logger_,
        "SO-101 read-only mirror activated");

      return CallbackReturn::SUCCESS;
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(logger_, "%s", e.what());

      bus_.close_port();

      return CallbackReturn::ERROR;
    }
  }

  hardware_interface::return_type read(
    const rclcpp::Time &,
    const rclcpp::Duration &) override
  {
    try
    {
      update_positions();

      return hardware_interface::return_type::OK;
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR(logger_, "%s", e.what());

      return hardware_interface::return_type::ERROR;
    }
  }

  hardware_interface::return_type write(
    const rclcpp::Time &,
    const rclcpp::Duration &) override
  {
    // Intentionally empty.
    // No motor commands are implemented.

    return hardware_interface::return_type::OK;
  }

  CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(logger_, "Mirror deactivated");

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State &) override
  {
    bus_.close_port();

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(
    const rclcpp_lifecycle::State &) override
  {
    bus_.close_port();

    RCLCPP_ERROR(
      logger_,
      "Communication stopped. Serial port closed.");

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State &) override
  {
    bus_.close_port();

    return CallbackReturn::SUCCESS;
  }

private:
  FeetechBus bus_;

  rclcpp::Logger logger_ =
    rclcpp::get_logger("so101_hardware");

  void update_positions()
  {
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