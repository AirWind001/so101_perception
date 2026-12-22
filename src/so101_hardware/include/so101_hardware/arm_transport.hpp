#pragma once
#include <array>
#include <memory>
#include <string>

namespace so101_hardware {
using JointPositions = std::array<double, 6>;
// Positions are corrected radians in SO-101 order. Only the five arm joints
// are commandable. A transport must hold the jaw at the measured position.
struct ArmTransport {
  virtual ~ArmTransport() = default;
  virtual void open(const std::string& port, const std::string& calibration,
                    const std::string& mode) = 0;
  virtual JointPositions read() = 0;
  virtual void activate() = 0;
  virtual void send(const JointPositions&, double dt) = 0;
};
std::unique_ptr<ArmTransport> make_home_transport();
}  // namespace so101_hardware
