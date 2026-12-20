#include "so101_pick_place/feetech.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <system_error>

namespace so101 {
namespace {
constexpr double per_rad = 4095.0 / (2 * pi);
int word(const std::vector<uint8_t>& b, size_t i) {
  return b.at(i) + (static_cast<int>(b.at(i + 1)) << 8);
}
[[noreturn]] void io_error(const std::string& note) {
  throw std::system_error(errno, std::generic_category(), note);
}
void check_ticks(const Motor& m, int pos) {
  if (pos < m.min_tick || pos > m.max_tick) {
    throw std::runtime_error(
        "Outside calibrated limits on motor " +
        std::to_string(m.id) +
        " | Position: " + std::to_string(pos) +
        " | Min: " + std::to_string(m.min_tick) +
        " | Max: " + std::to_string(m.max_tick) +
        " | Homing offset: " + std::to_string(m.offset)
    );
  }
}
}  // namespace

Calibration load_calibration(const std::string& filename, const Pose& zero_trim) {
  auto root = YAML::LoadFile(filename);  // A LeRobot JSON object is also valid YAML.
  Calibration cal{};
  if (!root.IsMap() || root.size() != 6)
    throw std::runtime_error("Expected six SO-101 follower joints");
  for (size_t i = 0; i < cal.size(); ++i) {
    const auto item = root[names[i]];
    Motor& m = cal[i];
    m.id = item["id"].as<int>();
    m.min_tick = item["range_min"].as<int>();
    m.max_tick = item["range_max"].as<int>();
    m.offset = item["homing_offset"].as<int>();
    if (m.id != static_cast<int>(i + 1) || item["drive_mode"].as<int>() != 0 || m.min_tick < 0 ||
        m.max_tick > 4095 || m.min_tick >= m.max_tick || m.offset < -2047 || m.offset > 2047 ||
        !(std::abs(zero_trim[i]) <= 5.0)) {
      throw std::runtime_error(std::string("Check standard follower calibration/trim for ") +
                               names[i]);
    }
    // The offset has already been applied by the servo. Follow LeRobot's
    // degree mode for the arm. Anchor the physical jaw angle at its closed stop.
    m.zero = (i == 5 ? m.min_tick - lower[5] * per_rad : (m.min_tick + m.max_tick) / 2.0) +
             rad(zero_trim[i]) * per_rad;
  }
  return cal;
}

Ticks encode(const Calibration& cal, const Pose& q) {
  validate(q);
  Ticks out{};
  for (size_t i = 0; i < q.size(); ++i) {
    out[i] = static_cast<int>(std::lround(cal[i].zero + q[i] * per_rad));
    check_ticks(cal[i], out[i]);
  }
  return out;
}

Pose decode(const Calibration& cal, const Ticks& ticks) {
  Pose q{};
  for (size_t i = 0; i < q.size(); ++i) {
    check_ticks(cal[i], ticks[i]);
    q[i] = (ticks[i] - cal[i].zero) / per_rad;
  }
  return q;
}

Bus::Bus(const std::string& port) {
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0)
    io_error("Open " + port);
  try {
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0)
      io_error("Serial port busy");
    termios t{};
    if (tcgetattr(fd_, &t) < 0)
      io_error("tcgetattr");
    cfmakeraw(&t);
    t.c_cflag &= ~(CSTOPB | CRTSCTS);
    t.c_cflag |= CLOCAL | CREAD;
    if (cfsetispeed(&t, B1000000) || cfsetospeed(&t, B1000000) || tcsetattr(fd_, TCSANOW, &t) ||
        tcflush(fd_, TCIFLUSH))
      io_error("Configure serial port");
  } catch (...) {
    ::close(fd_);
    throw;
  }
}
Bus::~Bus() {
  ::close(fd_);
}

void Bus::packet(int id, int opcode, const Bytes& args) {
  Bytes b{255, 255, static_cast<uint8_t>(id), static_cast<uint8_t>(args.size() + 2),
          static_cast<uint8_t>(opcode)};
  b.insert(b.end(), args.begin(), args.end());
  b.push_back(static_cast<uint8_t>(~std::accumulate(b.begin() + 2, b.end(), 0)));
  if (::write(fd_, b.data(), b.size()) != static_cast<ssize_t>(b.size())) {
    throw std::runtime_error("Incomplete STS3215 serial write");
  }
}

Bus::Bytes Bus::read_bytes(int id, int reg, int count) {
  using Clock = std::chrono::steady_clock;
  packet(id, 2, {static_cast<uint8_t>(reg), static_cast<uint8_t>(count)});
  Bytes b(count + 6);
  size_t n = 0;
  const auto until = Clock::now() + std::chrono::milliseconds(60);
  while (n < b.size()) {
    const auto left =
        std::chrono::duration_cast<std::chrono::milliseconds>(until - Clock::now()).count();
    pollfd p{fd_, POLLIN, 0};
    if (left <= 0 || ::poll(&p, 1, static_cast<int>(left)) <= 0 || !(p.revents & POLLIN)) {
      throw std::runtime_error("No valid reply from motor " + std::to_string(id));
    }
    const auto r = ::read(fd_, b.data() + n, b.size() - n);
    if (r <= 0)
      throw std::runtime_error("Serial read failed");
    n += static_cast<size_t>(r);
  }
  if (b[0] != 255 || b[1] != 255 || b[2] != id || b[3] != count + 2 ||
      (std::accumulate(b.begin() + 2, b.end(), 0) & 255) != 255 || b[4] != 0) {
    throw std::runtime_error("Invalid reply or fault from motor " + std::to_string(id) +
                             ", status byte " + std::to_string(b[4]));
  }
  return Bytes(b.begin() + 5, b.end() - 1);
}

void Bus::inspect(const Calibration& cal) {
  for (const auto& m : cal) {
    const auto b = read_bytes(m.id, 3, 31);
    const auto raw = word(b, 28);  // EEPROM register 31, sign at bit 11
    const int offset = (raw & 2048) ? -(raw & 2047) : raw;
    if (word(b, 0) != 777 || b[2] != m.id || word(b, 6) != m.min_tick || word(b, 8) != m.max_tick ||
        offset != m.offset || b[30] != 0) {
      throw std::runtime_error("Model, ID, calibration or position mode mismatch at motor " +
                               std::to_string(m.id));
    }
  }
}

Ticks Bus::feedback(const Calibration& cal) {
  const auto pos = diagnostic_feedback();
  for (const auto& m : cal)
    check_ticks(m, pos[m.id - 1]);
  return pos;
}

Ticks Bus::diagnostic_feedback() {
  Ticks pos{};
  for (int id = 1; id <= 6; ++id) {
    const auto b = read_bytes(id, 40, 26);
    if (armed_ && b[0] != 1) {
      throw std::runtime_error("Lost torque on motor " + std::to_string(id));
    }
    // A broadcast sync write has no per-servo acknowledgment. Confirm its
    // goal register in every subsequent feedback frame, including HOLD.
    if (armed_ && word(b, 2) != commanded_[id - 1]) {
      throw std::runtime_error("Goal readback mismatch on motor " + std::to_string(id));
    }
    if (b[23] >= 60 || b[25] != 0) {
      throw std::runtime_error("Temperature or status fault on motor " + std::to_string(id));
    }
    pos[id - 1] = word(b, 16);

  }
  return pos;
}

void Bus::command(const Ticks& ticks) {
  Bytes data{42, 6};
  for (size_t i = 0; i < ticks.size(); ++i) {
    // 460 ticks/s is about 40 deg/s. Limit jaw speed to 30 deg/s.
    const int speed = i == 5 ? 340 : 460;
    data.push_back(static_cast<uint8_t>(i + 1));
    for (int v : {ticks[i], 0, speed}) {
      data.push_back(static_cast<uint8_t>(v));
      data.push_back(static_cast<uint8_t>(v >> 8));
    }
  }
  packet(254, 0x83, data);  // broadcast sync write
  commanded_ = ticks;
}

void Bus::torque(bool enable) {
  Bytes data{40, 1};
  for (int id = 1; id <= 6; ++id) {
    data.push_back(static_cast<uint8_t>(id));
    data.push_back(static_cast<uint8_t>(enable));
  }
  packet(254, 0x83, data);
  for (int id = 1; id <= 6; ++id) {
    if (read_bytes(id, 40, 1)[0] != static_cast<int>(enable)) {
      throw std::runtime_error("Could not confirm torque on motor " + std::to_string(id));
    }
  }
}

void Bus::arm(const Calibration& cal, const Ticks& initial) {
  for (const auto& m : cal)
    check_ticks(m, initial[m.id - 1]);
  // Do not enable torque toward an old goal or raise a lower existing cap.
  const int cap = std::min(250, word(read_bytes(6, 48, 2), 0));
  if (cap == 0)
    throw std::runtime_error("Jaw torque limit is zero");
  packet(254, 0x83, {48, 2, 6, static_cast<uint8_t>(cap), 0});
  if (word(read_bytes(6, 48, 2), 0) != cap)
    throw std::runtime_error("Jaw torque limit did not latch");
  command(initial);
  for (const auto& m : cal) {
    const auto b = read_bytes(m.id, 42, 16);
    if (word(b, 0) != initial[m.id - 1] || std::abs(word(b, 14) - initial[m.id - 1]) > 18) {
      throw std::runtime_error("Arm moved or goal did not latch before torque enable");
    }
  }
  torque(true);
  armed_ = true;
}

void Bus::release() {
  torque(false);
  armed_ = false;
}
}  // namespace so101
