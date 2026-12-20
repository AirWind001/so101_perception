#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sstream>
#include <thread>
#include <utility>

#include "so101_pick_place/feetech.hpp"
#include "so101_pick_place/seated_check.hpp"

namespace so101 {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using State = sensor_msgs::msg::JointState;

std::string angles(const Pose& q) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(1);
  for (const double v : q) out << " " << deg(v);
  return out.str();
}

// ros2 launch pipes stdin. Read from its controlling terminal instead.
// Never start motion if this terminal cannot receive a stop request.
class Keys {
 public:
  enum class Event { None, Stop, Home, Other };
  Keys() {
    fd_ = ::open("/dev/tty", O_RDWR | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
    if (fd_ < 0 || tcgetpgrp(fd_) != getpgrp() || tcgetattr(fd_, &old_) < 0)
      fail();
    auto t = old_;
    t.c_lflag &= ~(ICANON | ECHO | ECHONL | IEXTEN);
    t.c_lflag |= ISIG;
    t.c_iflag &= ~(IXON | IXOFF);
    t.c_cc[VSUSP] = _POSIX_VDISABLE;
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &t) != 0)
      fail();
  }
  Keys(const Keys&) = delete;
  Keys& operator=(const Keys&) = delete;
  ~Keys() {
    tcsetattr(fd_, TCSAFLUSH, &old_);
    ::close(fd_);
  }

  Event poll(int timeout_ms = 0) const {
    if (tcgetpgrp(fd_) != getpgrp())
      throw std::runtime_error("Lost foreground control of terminal");
    pollfd p{fd_, POLLIN, 0};
    const int n = ::poll(&p, 1, timeout_ms);
    if (!n)
      return Event::None;
    if (n < 0 || (p.revents & (POLLHUP | POLLERR | POLLNVAL)))
      throw std::runtime_error("Stop terminal unavailable");
    char bytes[256];
    const auto count = ::read(fd_, bytes, sizeof(bytes));
    if (count <= 0)
      throw std::runtime_error("Cannot read stop terminal");
    if (std::find(bytes, bytes + count, ' ') != bytes + count || count == sizeof(bytes))
      return Event::Stop;
    if (count == 1 && (bytes[0] == 'h' || bytes[0] == 'H'))
      return Event::Home;
    return Event::Other;
  }

 private:
  [[noreturn]] void fail() {
    if (fd_ >= 0)
      ::close(fd_);
    throw std::runtime_error("Motion requires a foreground terminal for SPACE to stop");
  }
  int fd_ = -1;
  termios old_{};
};

// Match unmodified motor calibration and the folded encoder pattern.
bool matches_rest(const Calibration& cal, const Ticks& ticks) {
  constexpr Ticks offsets{-1812, -897, -1825, -1587, -368, 645};
  constexpr Ticks minimum{736, 842, 897, 832, 0, 2041};
  constexpr Ticks maximum{3456, 3240, 3096, 3143, 4095, 3488};
  for (size_t i = 0; i < ticks.size(); ++i) {
    if (cal[i].offset != offsets[i] || cal[i].min_tick != minimum[i] ||
        cal[i].max_tick != maximum[i])
      return false;
    if (ticks[i] < (i == 5 ? rest_ticks[i] : minimum[i]) || ticks[i] > maximum[i])
      return false;
    // Pan and roll are absolute windows around the commanded home.
    const double delta = (ticks[i] - rest_ticks[i]) * 360.0 / 4095;
    if (i == 0 || i == 4) {
      const double center = (minimum[i] + maximum[i]) / 2.0;
      if (std::abs((ticks[i] - center) * 360.0 / 4095) > start_limit(i, 0))
        return false;
    } else if (std::abs(delta) > (i == 5 ? 25.0 : i == 3 ? 6.0 : 3.0)) {
      return false;
    }
  }
  return true;
}

// The wider diagnostic window also covers a previously observed jaw reading
// below EEPROM minimum. Never use that reading to arm or write a goal.
bool departure_allowed(const Calibration& cal, const Ticks& ticks) {
  if (!matches_rest(cal, ticks) || ticks[5] < cal[5].min_tick)
    return false;
  // Around the two observed stable rests. Limit the wrist bend while low.
  return ticks[1] >= 848 && ticks[1] <= 870 && ticks[2] >= 3075 &&
         ticks[2] <= 3095 && ticks[3] >= 2825 && ticks[3] <= 2896;
}

void run(rclcpp::Node& node) {
  const auto log = node.get_logger();
  const auto mode = node.declare_parameter<std::string>("mode", "check");
  const auto file = node.declare_parameter<std::string>("seated_file", "");
  if (mode != "capture" && mode != "home" && mode != "check" && mode != "hover" && mode != "run" && mode != "release") {
    throw std::runtime_error("mode must be check, capture, home, hover, run or release");
  }
  const auto filename = node.declare_parameter<std::string>("calibration", "");
  const auto port = node.declare_parameter<std::string>("port", "/dev/ttyACM0");
  const auto trims =
      node.declare_parameter<std::vector<double>>("zero_trim_deg", std::vector<double>(6, 0));
  if (trims.size() != 6)
    throw std::runtime_error("zero_trim_deg requires 6 entries");
  Pose trim{};
  std::copy(trims.begin(), trims.end(), trim.begin());
  const auto cal = load_calibration(filename, trim);
  const Settings settings{rad(node.declare_parameter("grip_deg", 5.5)),
                          node.declare_parameter("height_trim_mm", 0.0) / 1000,
                          node.declare_parameter("speed", 0.65), mode == "hover", mode == "home"};
  Bus bus(port);
  bus.inspect(cal);
  if (mode == "release") {
    bus.release();
    RCLCPP_INFO(log, "Torque disabled. Keep the arm supported.");
    return;
  }
  const auto first = bus.diagnostic_feedback();
  const bool natural = matches_rest(cal, first);
  if (natural) {
    const auto& initial = first;
    for (int k = 0; k < 10; ++k) {
      std::this_thread::sleep_for(50ms);
      const auto next = bus.diagnostic_feedback();
      if (!matches_rest(cal, next))
        throw std::runtime_error("Left the natural rest window");
      for (size_t i = 0; i < next.size(); ++i)
        if (std::abs(next[i] - initial[i]) > 5)
          throw std::runtime_error("Unstable rest reading");
    }
    const auto estimated = reference_estimate(initial);
    for (size_t i = 0; i < initial.size(); ++i) {
      const double raw = (initial[i] - cal[i].zero) * 360.0 / 4095;
      const double estimate = deg(estimated[i]);
      RCLCPP_INFO(log, "%s rest ticks=%d calibrated=[%d,%d] encoder_deg=%.2f rest_estimate_deg=%.2f",
                  names[i], initial[i], cal[i].min_tick, cal[i].max_tick, raw, estimate);
    }
    RCLCPP_INFO(log, "Natural rest recognized. Seated check passed.");
    if (!departure_allowed(cal, first)) {
      if (mode == "check") {
        RCLCPP_WARN(log, "Diagnostic only. Outside departure window or calibrated jaw range. "
                         "No torque or goal writes.");
        return;
      }
      throw std::runtime_error("Outside departure window or calibrated jaw range");
    }
    for (double value : trim)
      if (value != 0.0)
        throw std::runtime_error("Recorded rest requires the original encoder trim");
    if (mode == "capture") {
      RCLCPP_INFO(log, "Built-in rest already recognized. No taught file or motor writes needed.");
      return;
    }
  }
  auto publisher = node.create_publisher<State>("joint_states", 10);
  auto read = [&]() {
    const auto ticks = bus.feedback(cal);
    auto q = decode(cal, ticks);
    if (mode == "check" || mode == "capture") {
      for (size_t i = 0; i < q.size(); ++i)
        RCLCPP_INFO(log, "%-16s ticks=%4d angle=%8.3f limits=[%8.3f,%8.3f] home=%8.3f",
                    names[i], ticks[i], deg(q[i]), deg(lower[i]), deg(upper[i]), deg(seated[i]));
    }
    if (q[5] < lower[5] && q[5] > lower[5] - rad(0.05))
      q[5] = lower[5];
    validate(q);
    State msg;
    msg.header.stamp = node.now();
    msg.name.assign(names.begin(), names.end());
    msg.position.assign(q.begin(), q.end());
    publisher->publish(msg);
    return q;
  };
  auto start = read();
  RCLCPP_INFO(log, "Measured degrees [pan lift elbow flex roll jaw]%s", angles(start).c_str());

  if (mode == "capture") {
    require_near(start, seated, 8);
    for (int k = 0; k < 10; ++k) {
      std::this_thread::sleep_for(50ms);
      const auto sample = decode(cal, bus.feedback(cal));
      require_near(sample, seated, 8);
      for (size_t i = 0; i < 6; ++i)
        if (std::abs(sample[i] - start[i]) > rad(0.5))
          throw std::runtime_error("Arm moved during capture. Reference unchanged.");
    }
    save_start(start, file);
    RCLCPP_INFO(log, "Saved seated reference to %s. No torque or goal writes.", file.c_str());
    return;
  }
  if (!natural)
    check_start(start, file);
  else if (!departure_allowed(cal, encode(cal, start)))
    throw std::runtime_error("Left departure window before preflight");

  auto preflight = [&](const std::vector<Step>& path) {
    for (const auto& step : path) {
      for (int k = 0; k <= 500; ++k) {
        encode(cal, step.sample(step.seconds * k / 500.0));
      }
      RCLCPP_INFO(log, "%s -> deg%s", step.name.c_str(), angles(step.to).c_str());
    }
  };
  auto path = natural ? depart_from_rest(start, settings) : plan(start, settings);
  preflight(path);
  if (mode == "check") {
    RCLCPP_INFO(log, "Read-only checks passed. No torque or goal writes.");
    return;
  }

  Keys keys;
  auto stopped = [&](int wait = 0) {
    return !rclcpp::ok() || keys.poll(wait) == Keys::Event::Stop || !rclcpp::ok();
  };
  RCLCPP_WARN(log,
              "Empty jaws required. SPACE stops, H only after HOLD. Enabling torque in 3 seconds.");
  auto until = Clock::now() + 3s;
  while (Clock::now() < until) {
    if (stopped(10)) {
      RCLCPP_WARN(log, "Cancelled before torque enable. No writes sent.");
      return;
    }
  }
  const auto initial = bus.feedback(cal);
  const auto now = decode(cal, initial);
  if (natural) {
    if (!departure_allowed(cal, initial))
      throw std::runtime_error("Left departure window during countdown");
  } else {
    check_start(now, file);
  }
  for (size_t i = 0; i < 6; ++i) {
    if (std::abs(now[i] - start[i]) > rad(1.5))
      throw std::runtime_error("Arm moved during countdown");
  }
  if (natural) {
    // Rebase on the last measured state. Never replay a stale first sample
    // toward a stop if the unsupported arm settled during the countdown.
    path = depart_from_rest(now, settings);
    preflight(path);
    if (bus.feedback(cal) != initial)
      throw std::runtime_error("Arm changed during final rest preflight");
  }
  if (stopped())
    return;
  bus.arm(cal, initial);
  RCLCPP_WARN(log, "Torque on. Clear the workspace. Motion in 2 s. SPACE stops.");
  Pose goal = now;

  auto checked = [&]() {
    const auto t = Clock::now();
    auto q = read();
    if (Clock::now() - t > 180ms)
      throw std::runtime_error("Stale servo data");
    for (size_t i = 0; i < 6; ++i) {
      if (std::abs(q[i] - goal[i]) > rad(i == 5 ? 8 : 5))
        throw std::runtime_error(std::string("Tracking error on ") + names[i]);
    }
    return q;
  };

  // False latches the abort. No continuation of the interrupted cycle.
  auto execute = [&](const Step& step) {
    RCLCPP_INFO(log, "Executing %s", step.name.c_str());
    auto last = Clock::now();
    double elapsed = 0;
    while (elapsed < step.seconds) {
      const auto cycle = Clock::now();
      if (stopped())
        return false;
      checked();
      const auto next = Clock::now();
      if (next - last > 180ms)
        throw std::runtime_error("Feedback was too slow");
      elapsed =
          std::min(step.seconds,
                   elapsed + std::min(0.050, std::chrono::duration<double>(next - last).count()));
      last = next;
      const auto candidate = step.sample(elapsed);
      const auto ticks = encode(cal, candidate);
      if (stopped())
        return false;
      bus.command(ticks);
      goal = candidate;
      while (Clock::now() < cycle + 40ms) {
        if (stopped(5))
          return false;
      }
    }
    const auto deadline = Clock::now() + 1200ms;
    while (true) {
      if (stopped())
        return false;
      const auto q = checked();
      bool settled = true;
      for (size_t i = 0; i < 6; ++i) {
        double tolerance = rad(1.8);
        if (i == 5 && step.possible_load && goal[5] < open_jaw)
          tolerance = rad(5);
        if (std::abs(q[i] - goal[i]) > tolerance)
          settled = false;
      }
      if (stopped())
        return false;
      if (settled)
        return true;
      if (Clock::now() > deadline)
        throw std::runtime_error("Could not settle after " + step.name +
                                 ". Measured deg" + angles(q) + " target deg" + angles(goal));
      if (stopped(15))
        return false;
    }
  };

  // Use a measured hold target. Preserve an established grasp command so
  // stopping the arm does not deliberately release the object.
  auto hold = [&](const Step& interrupted) {
    auto q = checked();
    const bool maintain_grip =
        interrupted.possible_load && std::abs(goal[5] - settings.grip) < rad(0.1);
    if (maintain_grip)
      q[5] = goal[5];
    if (!rclcpp::ok())
      return false;
    bus.command(encode(cal, q));
    goal = q;
    RCLCPP_WARN(log, "STOP requested. Holding with torque on. Waiting for stable feedback.");
    bool prompted = false;
    Pose previous = q;
    auto quiet = Clock::now();
    auto last = quiet;
    while (rclcpp::ok()) {
      const auto measured = checked();
      auto time = Clock::now();
      if (time - last > 180ms)
        throw std::runtime_error("Missed hold feedback");
      last = time;
      const auto event = keys.poll();
      bool steady = true;
      for (size_t i = 0; i < 6; i++) {
        if (std::abs(measured[i] - previous[i]) > rad(0.4) ||
            std::abs(measured[i] - goal[i]) > rad(i == 5 && maintain_grip ? 5 : 1.5))
          steady = false;
      }
      previous = measured;
      if (!steady || event == Keys::Event::Stop) {
        prompted = false;
        quiet = time;
      } else if (prompted && event == Keys::Event::Home) {
        Pose from = measured;
        from[5] = goal[5];
        auto back = recovery(from, interrupted, settings.speed);
        preflight(back);
        if (!rclcpp::ok())
          return false;
        // The next command loop will check for another stop before moving.
        path = std::move(back);
        RCLCPP_WARN(log, "Return confirmed. SPACE can stop recovery.");
        return true;
      } else if (event != Keys::Event::None) {
        quiet = time;
      } else if (!prompted && time - quiet >= 600ms) {
        RCLCPP_WARN(
            log,
            "HOLD. Check path and load. Press H only if clear to return. Ctrl+C exits holding. %s",
            interrupted.possible_load ? "Jaw command will be retained."
                                      : "Empty jaw will close at ready.");
        prompted = true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  };

  size_t index = 0;
  bool returning = false;
  bool paused = false;
  until = Clock::now() + 2s;
  while (Clock::now() < until && !paused) paused = stopped(10);
  while (rclcpp::ok() && index < path.size()) {
    const Step current = path[index];
    if (!paused && execute(current)) {
      ++index;
      continue;
    }
    if (!rclcpp::ok() || !hold(current))
      return;
    returning = true;
    paused = false;
    index = 0;
  }
  if (!rclcpp::ok())
    return;
  if (returning) {
    RCLCPP_WARN(log, "Abort recovery complete. Seated with torque on. %s",
                path.back().possible_load ? "Jaw retained. Support the load before releasing."
                                          : "Empty jaw closed.");
  } else {
    RCLCPP_INFO(log, "Cycle complete. Seated with torque on. Support before mode:=release.");
  }
}
}  // namespace so101

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("real_pick_place");
    so101::run(*node);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("real_pick_place"),
                 "%s. No further goals. Torque may still be on.", error.what());
    result = 1;
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return result;
}