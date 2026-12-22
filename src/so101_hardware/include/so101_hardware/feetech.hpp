#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "my_moveit_config/joints.hpp"

namespace so101 {
struct Motor {
  int id;
  int min_tick;
  int max_tick;
  int offset;
  double zero;  // encoder midpoint (closed endpoint for jaw)
  double correction = 0;  // additive radians from the mirror's joint_offsets.json
};
using Calibration = std::array<Motor, 6>;
using Ticks = std::array<int, 6>;
// Previously held stable without torque after the return from SRDF home.
inline constexpr Ticks sitting_ticks{2016, 941, 2976, 2754, 2047, 2044};
inline constexpr Pose sitting_pose{rad(.397802),rad(-100.62967),rad(84.08736),rad(66.72912),
                                   rad(-.043956),rad(-9.472527)};

// Start recognition only. Do not apply this allowance to release or tracking.
inline constexpr int closed_jaw_tolerance = 4;
void check_sit_start(const Ticks& ticks);
Calibration load_calibration(const std::string& filename, const Pose& zero_trim);
Ticks encode(const Calibration& cal, const Pose& q);
// Measurement only. This never authorizes out-of-range goals or torque.
Pose diagnostic_angles(const Calibration& cal, const Ticks& ticks);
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
  void require_passive();
  int held_gripper();
  void resume_hold(const Calibration& cal, const Ticks& goal);
  void release(const Calibration& cal);
  void command(const Ticks& ticks);

 private:
  using Bytes = std::vector<uint8_t>;
  int fd_ = -1;
  unsigned clean_reads_needed_ = 0;
  bool armed_ = false;
  Ticks commanded_{};
  void packet(int id, int opcode, const Bytes& args);
  Bytes read_bytes(int id, int reg, int count);
  void torque(bool enable);
};
}  // namespace so101
