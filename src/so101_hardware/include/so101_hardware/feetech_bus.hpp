#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

namespace so101_hardware
{

struct MotorConfig
{
  int id;
  const char * name;
  int min_tick;
  int max_tick;
  int offset;
};

// Calibration recorded previously on your SO-101.
// Replace these values if you recalibrate the motors.
inline constexpr std::array<MotorConfig, 6> motors{{
  {1, "shoulder_pan",  736, 3456, -1812},
  {2, "shoulder_lift", 842, 3240,  -897},
  {3, "elbow_flex",    897, 3096, -1825},
  {4, "wrist_flex",    832, 3143, -1587},
  {5, "wrist_roll",      0, 4095,  -368},
  {6, "gripper",      2041, 3488,   645}
}};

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

inline double ticks_to_radians(
  const MotorConfig & motor,
  int ticks)
{
  constexpr double pi = 3.14159265358979323846;
  constexpr double scale = 2.0 * pi / 4095.0;

  if (motor.id == 6)
  {
    // The calibrated closed gripper corresponds to -10 degrees.
    return (ticks - motor.min_tick) * scale
           - 10.0 * pi / 180.0;
  }

  const double center =
    (motor.min_tick + motor.max_tick) / 2.0;

  return (ticks - center) * scale;
}

inline double radians_to_degrees(double radians)
{
  return radians * 180.0 / 3.14159265358979323846;
}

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

  void open_port(const std::string & port)
  {
    close_port();

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);

    if (fd_ < 0)
    {
      throw std::runtime_error(
        "Cannot open " + port + ": " + std::strerror(errno));
    }

    try
    {
      if (::flock(fd_, LOCK_EX | LOCK_NB) < 0)
      {
        throw std::runtime_error("Serial port is locked");
      }

      termios tty{};

      if (::tcgetattr(fd_, &tty) != 0)
      {
        throw std::runtime_error("Cannot read serial settings");
      }

      ::cfmakeraw(&tty);

      if (::cfsetispeed(&tty, B1000000) != 0 ||
          ::cfsetospeed(&tty, B1000000) != 0)
      {
        throw std::runtime_error("Cannot set baud rate");
      }

      tty.c_cflag |= CLOCAL | CREAD;
      tty.c_cflag &= ~CSTOPB;
      tty.c_cflag &= ~PARENB;
      tty.c_cflag &= ~CRTSCTS;

      tty.c_cc[VMIN] = 0;
      tty.c_cc[VTIME] = 0;

      if (::tcsetattr(fd_, TCSANOW, &tty) != 0)
      {
        throw std::runtime_error("Cannot configure serial port");
      }

      ::tcflush(fd_, TCIFLUSH);
    }
    catch (...)
    {
      close_port();
      throw;
    }
  }

  void close_port()
  {
    if (fd_ >= 0)
    {
      ::close(fd_);
      fd_ = -1;
    }
  }

  MotorIdentity identify(int id)
  {
    const auto data = read_registers(id, 3, 31);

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

  void verify(const MotorConfig & motor)
  {
    const auto identity = identify(motor.id);

    if (identity.model != 777 ||
        identity.id != motor.id ||
        identity.minimum != motor.min_tick ||
        identity.maximum != motor.max_tick ||
        identity.offset != motor.offset ||
        identity.mode != 0)
    {
      throw std::runtime_error(
        std::string("Model or calibration mismatch: ") +
        motor.name);
    }
  }

  MotorFeedback feedback(int id)
  {
    const auto data = read_registers(id, 40, 26);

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

  static int word(
    const std::vector<uint8_t> & data,
    size_t index)
  {
    return static_cast<int>(data.at(index)) |
      (static_cast<int>(data.at(index + 1)) << 8);
  }

  std::vector<uint8_t> read_registers(
    int id,
    uint8_t address,
    uint8_t count)
  {
    if (fd_ < 0)
    {
      throw std::runtime_error("Serial port is closed");
    }

    if (id < 1 || id > 6)
    {
      throw std::runtime_error("Invalid motor ID");
    }

    // Feetech READ instruction only.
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

    request[7] = static_cast<uint8_t>(~checksum);

    const ssize_t sent =
      ::write(fd_, request.data(), request.size());

    if (sent != static_cast<ssize_t>(request.size()))
    {
      throw std::runtime_error("Failed to send read request");
    }

    std::vector<uint8_t> response(count + 6);

    size_t received = 0;

    const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(50);

    while (received < response.size())
    {
      const auto now = std::chrono::steady_clock::now();

      if (now >= deadline)
      {
        throw std::runtime_error(
          "Timeout reading motor ID " + std::to_string(id));
      }

      const int remaining =
        static_cast<int>(
          std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - now).count()) + 1;

      pollfd descriptor{fd_, POLLIN, 0};

      const int ready = ::poll(&descriptor, 1, remaining);

      if (ready < 0 && errno == EINTR)
      {
        continue;
      }

      if (ready <= 0 ||
          (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)))
      {
        throw std::runtime_error(
          "Serial timeout or disconnect on motor ID " +
          std::to_string(id));
      }

      const ssize_t n = ::read(
        fd_,
        response.data() + received,
        response.size() - received);

      if (n <= 0)
      {
        throw std::runtime_error("Failed to receive response");
      }

      received += static_cast<size_t>(n);
    }

    if (response[0] != 0xFF ||
        response[1] != 0xFF ||
        response[2] != id ||
        response[3] != count + 2)
    {
      throw std::runtime_error(
        "Invalid response from motor ID " + std::to_string(id));
    }

    uint8_t sum = 0;

    for (size_t i = 2; i < response.size(); ++i)
    {
      sum += response[i];
    }

    if (sum != 0xFF)
    {
      throw std::runtime_error("Invalid packet checksum");
    }

    if (response[4] != 0)
    {
      throw std::runtime_error(
        "Servo reported error " +
        std::to_string(response[4]) +
        " on ID " + std::to_string(id));
    }

    return std::vector<uint8_t>(
      response.begin() + 5,
      response.end() - 1);
  }
};

}  // namespace so101_hardware