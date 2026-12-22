#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

namespace so101_hardware
{

using json = nlohmann::json;

// ============================================================
// Joint names
// ============================================================

// These names must match the joints in the URDF.
// Calibration values are loaded from the LeRobot JSON file.

inline constexpr std::array<const char *, 6> joint_names{{
  "shoulder_pan",
  "shoulder_lift",
  "elbow_flex",
  "wrist_flex",
  "wrist_roll",
  "gripper"
}};

// ============================================================
// Motor data structures
// ============================================================

struct MotorConfig
{
  int id;
  const char * name;
  int min_tick;
  int max_tick;
  int offset;
  int drive_mode;
};

using Calibration = std::array<MotorConfig, 6>;

struct MotorFeedback
{
  int position;
  int torque;
  double voltage;
  int temperature;
  int status;
};

struct MotorIdentity
{
  int model;
  int id;
  int minimum;
  int maximum;
  int offset;
  int mode;
};

// ============================================================
// Calibration file location
// ============================================================

inline std::string default_calibration_path()
{
  // Optional override for another follower calibration.

  const char * custom_path =
    std::getenv("SO101_CALIBRATION_FILE");

  if (custom_path != nullptr &&
      std::strlen(custom_path) > 0)
  {
    return std::string(custom_path);
  }

  const char * home = std::getenv("HOME");

  if (home == nullptr)
  {
    throw std::runtime_error(
      "HOME environment variable is not available");
  }

  const std::filesystem::path path =
    std::filesystem::path(home)
    / ".cache"
    / "huggingface"
    / "lerobot"
    / "calibration"
    / "robots"
    / "so_follower"
    / "my_awesome_follower_arm.json";

  return path.string();
}

// ============================================================
// Calibration JSON loader
// ============================================================

inline Calibration load_calibration(
  const std::string & filename)
{
  std::ifstream file(filename);

  if (!file.is_open())
  {
    throw std::runtime_error(
      "Cannot open calibration file: " + filename);
  }

  json data;

  try
  {
    file >> data;
  }
  catch (const json::exception & e)
  {
    throw std::runtime_error(
      std::string("Invalid calibration JSON: ") +
      e.what());
  }

  if (!data.is_object())
  {
    throw std::runtime_error(
      "Calibration JSON must contain an object");
  }

  Calibration calibration{};

  std::set<int> used_ids;

  for (size_t i = 0; i < joint_names.size(); ++i)
  {
    const std::string name = joint_names[i];

    if (!data.contains(name))
    {
      throw std::runtime_error(
        "Missing joint in calibration file: " + name);
    }

    const auto & joint = data.at(name);

    if (!joint.is_object())
    {
      throw std::runtime_error(
        "Invalid calibration entry for " + name);
    }

    auto get_integer =
      [&](const std::string & key) -> int
      {
        if (!joint.contains(key) ||
            !joint.at(key).is_number_integer())
        {
          throw std::runtime_error(
            "Missing or invalid field " +
            key + " for " + name);
        }

        const auto & value = joint.at(key);

        if (value.is_number_unsigned())
        {
          const auto number =
            value.get<std::uint64_t>();

          if (number > 4095)
          {
            throw std::runtime_error(
              "Integer out of range for " +
              name + "/" + key);
          }

          return static_cast<int>(number);
        }

        const auto number =
          value.get<std::int64_t>();

        if (number < -4095 || number > 4095)
        {
          throw std::runtime_error(
            "Integer out of range for " +
            name + "/" + key);
        }

        return static_cast<int>(number);
      };

    MotorConfig motor{};

    motor.name = joint_names[i];

    motor.id = get_integer("id");

    motor.min_tick = get_integer("range_min");

    motor.max_tick = get_integer("range_max");

    motor.offset = get_integer("homing_offset");

    motor.drive_mode = get_integer("drive_mode");

    // Validate motor ID.

    if (motor.id < 1 || motor.id > 6)
    {
      throw std::runtime_error(
        "Unexpected motor ID for " + name);
    }

    // Detect duplicate motor IDs.

    if (!used_ids.insert(motor.id).second)
    {
      throw std::runtime_error(
        "Duplicate motor ID in calibration file: " +
        std::to_string(motor.id));
    }

    // Validate encoder limits.

    if (motor.min_tick < 0 ||
        motor.max_tick > 4095 ||
        motor.min_tick >= motor.max_tick)
    {
      throw std::runtime_error(
        "Invalid encoder range for " + name);
    }

    // STS3215 homing offset is sign-magnitude encoded.

    if (motor.offset < -2047 ||
        motor.offset > 2047)
    {
      throw std::runtime_error(
        "Invalid homing offset for " + name);
    }

    // This implementation uses the existing SO-101
    // encoder direction convention.

    if (motor.drive_mode != 0)
    {
      throw std::runtime_error(
        "Unsupported drive_mode for " + name +
        ". Verify the direction convention.");
    }

    calibration[i] = motor;
  }

  std::cout
    << "Loaded calibration file: "
    << filename
    << std::endl;

  return calibration;
}

// ============================================================
// Encoder position conversion
// ============================================================

inline double ticks_to_radians(
  const MotorConfig & motor,
  int ticks)
{
  constexpr double pi =
    3.14159265358979323846;

  constexpr double scale =
    2.0 * pi / 4095.0;

  // Gripper uses the calibrated minimum as its
  // reference for the closed position.

  if (std::strcmp(motor.name, "gripper") == 0)
  {
    return
      (ticks - motor.min_tick) * scale
      - 10.0 * pi / 180.0;
  }

  // Remaining joints use the calibrated midpoint.

  const double center =
    (motor.min_tick + motor.max_tick) / 2.0;

  return (ticks - center) * scale;
}

inline double radians_to_degrees(double radians)
{
  return radians * 180.0 /
    3.14159265358979323846;
}

// ============================================================
// Feetech serial communication
// ============================================================

class FeetechBus
{
public:

  FeetechBus() = default;

  FeetechBus(const FeetechBus &) = delete;

  FeetechBus & operator=(const FeetechBus &) = delete;

  ~FeetechBus()
  {
    close_port();
  }

  // ----------------------------------------------------------
  // Access loaded motor calibration
  // ----------------------------------------------------------

  const Calibration & motors() const
  {
    if (!calibration_loaded_)
    {
      throw std::runtime_error(
        "Calibration has not been loaded");
    }

    return calibration_;
  }

  // ----------------------------------------------------------
  // Open serial communication
  // ----------------------------------------------------------

  void open_port(
    const std::string & port,
    const std::string & calibration_file =
      default_calibration_path())
  {
    close_port();

    calibration_loaded_ = false;

    // Load calibration before accessing the serial port.

    calibration_ =
      load_calibration(calibration_file);

    calibration_loaded_ = true;

    fd_ = ::open(
      port.c_str(),
      O_RDWR | O_NOCTTY | O_CLOEXEC);

    if (fd_ < 0)
    {
      throw std::runtime_error(
        "Cannot open " + port +
        ": " + std::strerror(errno));
    }

    try
    {
      if (::flock(fd_, LOCK_EX | LOCK_NB) < 0)
      {
        throw std::runtime_error(
          "Serial port is locked");
      }

      termios tty{};

      if (::tcgetattr(fd_, &tty) != 0)
      {
        throw std::runtime_error(
          "Cannot read serial settings");
      }

      ::cfmakeraw(&tty);

      if (::cfsetispeed(&tty, B1000000) != 0 ||
          ::cfsetospeed(&tty, B1000000) != 0)
      {
        throw std::runtime_error(
          "Cannot set baud rate");
      }

      tty.c_cflag |= CLOCAL | CREAD;

      tty.c_cflag &= ~CSTOPB;
      tty.c_cflag &= ~PARENB;
      tty.c_cflag &= ~CRTSCTS;

      tty.c_cc[VMIN] = 0;
      tty.c_cc[VTIME] = 0;

      if (::tcsetattr(fd_, TCSANOW, &tty) != 0)
      {
        throw std::runtime_error(
          "Cannot configure serial port");
      }

      ::tcflush(fd_, TCIFLUSH);
    }
    catch (...)
    {
      close_port();

      throw;
    }
  }

  // ----------------------------------------------------------
  // Close serial port
  // ----------------------------------------------------------

  void close_port()
  {
    if (fd_ >= 0)
    {
      ::close(fd_);

      fd_ = -1;
    }
  }

  // ----------------------------------------------------------
  // Read motor EEPROM information
  // ----------------------------------------------------------

  MotorIdentity identify(int id)
  {
    const auto data =
      read_registers(id, 3, 31);

    const int raw_offset = word(data, 28);

    const int offset =
      (raw_offset & 2048)
      ? -(raw_offset & 2047)
      : raw_offset;

    return {
      word(data, 0),
      data.at(2),
      word(data, 6),
      word(data, 8),
      offset,
      data.at(30)
    };
  }

  // ----------------------------------------------------------
  // Compare EEPROM with LeRobot calibration JSON
  // ----------------------------------------------------------

  void verify(const MotorConfig & motor)
  {
    const auto identity = identify(motor.id);

    const std::string name = motor.name;

    if (identity.model != 777)
    {
      throw std::runtime_error(
        "Unexpected motor model for " + name +
        ". Received " +
        std::to_string(identity.model));
    }

    if (identity.id != motor.id)
    {
      throw std::runtime_error(
        "Motor ID mismatch for " + name);
    }

    if (identity.minimum != motor.min_tick)
    {
      throw std::runtime_error(
        name + " minimum mismatch. JSON=" +
        std::to_string(motor.min_tick) +
        " EEPROM=" +
        std::to_string(identity.minimum));
    }

    if (identity.maximum != motor.max_tick)
    {
      throw std::runtime_error(
        name + " maximum mismatch. JSON=" +
        std::to_string(motor.max_tick) +
        " EEPROM=" +
        std::to_string(identity.maximum));
    }

    if (identity.offset != motor.offset)
    {
      throw std::runtime_error(
        name + " homing offset mismatch. JSON=" +
        std::to_string(motor.offset) +
        " EEPROM=" +
        std::to_string(identity.offset));
    }

    if (identity.mode != 0)
    {
      throw std::runtime_error(
        name + " is not in position mode");
    }
  }

  // ----------------------------------------------------------
  // Read live motor feedback
  // ----------------------------------------------------------

  MotorFeedback feedback(int id)
  {
    const auto data =
      read_registers(id, 40, 26);

    return {
      word(data, 16),
      data.at(0),
      data.at(22) / 10.0,
      data.at(23),
      data.at(25)
    };
  }

private:

  int fd_ = -1;

  Calibration calibration_{};

  bool calibration_loaded_ = false;

  // ----------------------------------------------------------
  // Convert two bytes to an integer
  // ----------------------------------------------------------

  static int word(
    const std::vector<uint8_t> & data,
    size_t index)
  {
    return
      static_cast<int>(data.at(index)) |
      (static_cast<int>(data.at(index + 1)) << 8);
  }

  // ----------------------------------------------------------
  // Feetech READ instruction
  // ----------------------------------------------------------

  std::vector<uint8_t> read_registers(
    int id,
    uint8_t address,
    uint8_t count)
  {
    if (fd_ < 0)
    {
      throw std::runtime_error(
        "Serial port is closed");
    }

    if (id < 1 || id > 6)
    {
      throw std::runtime_error(
        "Invalid motor ID");
    }

    // Only the READ instruction is implemented.

    std::array<uint8_t, 8> request{
      0xFF,
      0xFF,
      static_cast<uint8_t>(id),
      0x04,
      0x02,
      address,
      count,
      0x00
    };

    uint8_t checksum = 0;

    for (size_t i = 2; i < 7; ++i)
    {
      checksum += request[i];
    }

    request[7] =
      static_cast<uint8_t>(~checksum);

    const ssize_t sent =
      ::write(fd_, request.data(), request.size());

    if (sent != static_cast<ssize_t>(request.size()))
    {
      throw std::runtime_error(
        "Failed to send read request");
    }

    std::vector<uint8_t> response(count + 6);

    size_t received = 0;

    const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(50);

    while (received < response.size())
    {
      const auto now =
        std::chrono::steady_clock::now();

      if (now >= deadline)
      {
        throw std::runtime_error(
          "Timeout reading motor ID " +
          std::to_string(id));
      }

      const int remaining =
        static_cast<int>(
          std::chrono::duration_cast<
            std::chrono::milliseconds>(
              deadline - now).count()) + 1;

      pollfd descriptor{fd_, POLLIN, 0};

      const int ready =
        ::poll(&descriptor, 1, remaining);

      if (ready < 0 && errno == EINTR)
      {
        continue;
      }

      if (ready <= 0 ||
          (descriptor.revents &
            (POLLERR | POLLHUP | POLLNVAL)))
      {
        throw std::runtime_error(
          "Serial timeout or disconnect on motor ID " +
          std::to_string(id));
      }

      const ssize_t n = ::read(
        fd_,
        response.data() + received,
        response.size() - received);

      if (n < 0 && errno == EINTR)
      {
        continue;
      }

      if (n <= 0)
      {
        throw std::runtime_error(
          "Failed to receive response");
      }

      received += static_cast<size_t>(n);
    }

    if (response[0] != 0xFF ||
        response[1] != 0xFF ||
        response[2] != id ||
        response[3] != count + 2)
    {
      throw std::runtime_error(
        "Invalid response from motor ID " +
        std::to_string(id));
    }

    uint8_t sum = 0;

    for (size_t i = 2; i < response.size(); ++i)
    {
      sum += response[i];
    }

    if (sum != 0xFF)
    {
      throw std::runtime_error(
        "Invalid packet checksum");
    }

    if (response[4] != 0)
    {
      throw std::runtime_error(
        "Servo reported error " +
        std::to_string(response[4]) +
        " on ID " +
        std::to_string(id));
    }

    return std::vector<uint8_t>(
      response.begin() + 5,
      response.end() - 1);
  }
};

}  // namespace so101_hardware