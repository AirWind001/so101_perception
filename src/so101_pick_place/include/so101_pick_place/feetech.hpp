#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "so101_pick_place/motion.hpp"

namespace so101 {
struct Motor {
  int id;
  int min_tick;
  int max_tick;
  int offset;
  double zero;
};
using Calibration = std::array<Motor, 6>;
using Ticks = std::array<int, 6>;

Calibration load_calibration(const std::string& filename, const Pose& zero_trim);
Ticks encode(const Calibration& cal, const Pose& q);
Pose decode(const Calibration& cal, const Ticks& ticks);

// STS3215 protocol 0, 1 Mbaud, little endian. Only volatile registers
// 40 (torque), 42-47 (motion) and 48-49 (jaw torque cap) can be written.
class Bus {
 public:
  explicit Bus(const std::string& port);
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
  ~Bus();

  void inspect(const Calibration& cal);
  Ticks feedback(const Calibration& cal);
  // Raw diagnostic readings must never be passed to arm() or command().
  Ticks diagnostic_feedback();
  void arm(const Calibration& cal, const Ticks& initial);
  void release();
  void command(const Ticks& ticks);

 private:
  using Bytes = std::vector<uint8_t>;
  int fd_ = -1;
  bool armed_ = false;
  Ticks commanded_{};
  void packet(int id, int opcode, const Bytes& args);
  Bytes read_bytes(int id, int reg, int count);
  void torque(bool enable);
};
}  // namespace so101