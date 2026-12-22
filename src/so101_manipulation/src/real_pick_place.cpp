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

#include "so101_hardware/feetech.hpp"
#include "so101_manipulation/seated_check.hpp"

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

// Match the seated photo and this follower's verified encoder calibration.
// The older profile below allows two excess elbow ticks for diagnostics only.
bool camera_rest(const Calibration& cal, const Ticks& ticks) {
  // Recalibrated follower, measured at rest with the jaw closed.
  constexpr Ticks current_offsets{-1813, -908, -1777, -1551, 575, 632};
  constexpr Ticks current_min{710, 846, 839, 799, 0, 2038};
  constexpr Ticks current_max{3454, 3273, 3051, 3142, 4095, 3528};
  bool current = true;
  for (size_t i = 0; i < cal.size(); ++i)
    current &= cal[i].offset == current_offsets[i] && cal[i].min_tick == current_min[i] &&
               cal[i].max_tick == current_max[i] && ticks[i] >= current_min[i] &&
               ticks[i] <= current_max[i];
  if (current) {
    auto q = diagnostic_angles(cal, ticks);
    return std::abs(deg(q[0])) <= 12 && std::abs(deg(q[4])) <= 100 &&
           std::abs(deg(q[1]) + 107.4) < 1.5 && std::abs(deg(q[2]) - 90.42) < 1.5 &&
           std::abs(deg(q[3]) - 76.14) < 3 && ticks[5] <= 2050;
  }
  constexpr Ticks offsets{-1798, -817, -1867, -1556, 630, 652};
  constexpr Ticks minimum{847, 770, 936, 847, 0, 2041};
  constexpr Ticks maximum{3211, 3162, 3135, 3131, 4095, 2047};
  for (size_t i = 0; i < ticks.size(); ++i)
    if (cal[i].offset != offsets[i] || cal[i].min_tick != minimum[i] ||
        cal[i].max_tick != maximum[i] || ticks[i] < minimum[i] ||
        ticks[i] > maximum[i] + (i == 2 ? 2 : 0))
      return false;
  const Pose q = diagnostic_angles(cal, ticks);
  return std::abs(deg(q[0])) <= 12 && std::abs(deg(q[4])) <= 100 &&
         ticks[1] <= 787 && ticks[2] >= 3120 && ticks[3] >= 2800 && ticks[3] <= 2894 &&
         std::abs(deg(q[1]) + 107.27) < 2 && std::abs(deg(q[2]) - 90.43) < 2 &&
         std::abs(deg(q[3]) - 76.30) < 6;
}

// Match unmodified motor calibration and the folded encoder pattern.
bool matches_rest(const Calibration& cal, const Ticks& ticks) {
  if (camera_rest(cal, ticks)) return true;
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
  if (camera_rest(cal, ticks)) return ticks[2] <= cal[2].max_tick;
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
  const bool cycle = mode == "cycle" || mode == "cycle_check";
  if (!cycle && mode != "check_home" && mode != "capture" && mode != "home" && mode != "check" && mode != "hover" && mode != "run" && mode != "release") {
    throw std::runtime_error("mode must be check_home, check, capture, home, hover, run or release");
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
                          node.declare_parameter("speed", 0.65), mode == "hover", mode == "home" || mode == "check_home"};
  Bus bus(port);
  bus.inspect(cal);
  if (mode == "release") {
    bus.release(cal);
    RCLCPP_INFO(log, "Torque disabled. Keep the arm supported.");
    return;
  }
  const auto first = bus.diagnostic_feedback();
  if (cycle) {
    bus.require_passive();
    if (encode(cal, sitting_pose) != sitting_ticks)
      throw std::runtime_error("Sit calibration changed");
  }
  const bool natural = !cycle && matches_rest(cal, first);
  const bool check_only = mode == "check" || mode == "check_home" || mode == "cycle_check";
  const auto measured = diagnostic_angles(cal, first);
  RCLCPP_INFO(log, "Calibrated degrees [pan lift elbow flex roll jaw]%s", angles(measured).c_str());
  if (mode == "check_home") {
    const auto target = encode(cal, seated);
    for (size_t i = 0; i < first.size(); ++i)
      RCLCPP_INFO(log, "%s: observed %d ticks (%.3f deg), allowed [%d,%d], home %d ticks",
                  names[i], first[i], deg(measured[i]), cal[i].min_tick, cal[i].max_tick, target[i]);
    const auto home_issue = geometry_error(seated);
    const auto start_issue = geometry_error(measured);
    RCLCPP_INFO(log, "MoveIt folded home: %s", home_issue.empty() ? "clear" : home_issue.c_str());
    RCLCPP_INFO(log, "MoveIt measured start: %s", start_issue.empty() ? "clear" : start_issue.c_str());
  }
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
    if (camera_rest(cal, first)) {
      RCLCPP_INFO(log, "Camera-calibrated seated pose recognized.");
      if (!departure_allowed(cal, first))
        throw std::runtime_error("Passive elbow_flex reading " + std::to_string(first[2]) +
          " exceeds stored maximum " + std::to_string(cal[2].max_tick) +
          ". Start blocked. No torque or goal writes. Verify the physical elbow endpoint");
    } else {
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
    }
    for (double value : trim)
      if (value != 0.0)
        throw std::runtime_error("Recorded rest requires the original encoder trim");
    if (mode == "capture") {
      RCLCPP_INFO(log, "Built-in rest already recognized. No taught file or motor writes needed.");
      return;
    }
  }
  // Publish corrected measurements once, separately from the mirror's raw topic.
  auto publisher = node.create_publisher<State>("calibrated_joint_states", 10);
  auto read = [&]() {
    const auto ticks = bus.feedback(cal);
    auto q = decode(cal, ticks);
    if (check_only || mode == "capture") {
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
  if (!natural && !cycle)
    check_start(start, file);
  else if (natural && !departure_allowed(cal, encode(cal, start)))
    throw std::runtime_error("Left departure window before preflight");

  auto build_path = [&](const Pose& q) {
    if (!cycle) return natural ? depart_from_rest(q, settings) : plan(q, settings);
    const auto ticks=encode(cal,q);
    check_sit_start(ticks);
    auto steps=plan(seated, settings);
    // A wider start must not increase the approach speed. Peak derivative
    // of the quintic blend is 1.875 times the mean joint speed.
    double seconds=6.;
    for (size_t i=0; i<5; ++i)
      seconds=std::max(seconds,1.875*std::abs(q[i]-seated[i])/rad(10));
    steps.front()=Step{"clear sitting pose", seconds, q, seated, travel, travel, 0, true};
    steps.push_back(Step{"return to measured sit", 6., seated, sitting_pose, 0, 0, 0, true});
    return steps;
  };
  auto preflight = [&](const std::vector<Step>& path) {
    for (const auto& step : path) {
      for (int k = 0; k <= 500; ++k) {
        const auto sample = step.sample(step.seconds * k / 500.0);
        const auto ticks = encode(cal,sample);
        if (cycle) {
          auto problem=geometry_error(sample);
          if (problem.empty()) problem=geometry_error(decode(cal,ticks));
          if (!problem.empty()) throw std::runtime_error(step.name + " " + problem);
        }
      }
      RCLCPP_INFO(log, "%s -> deg%s", step.name.c_str(), angles(step.to).c_str());
    }
  };
  auto path = build_path(start);
  preflight(path);
  check_home_geometry(path);
  RCLCPP_INFO(log, "%s", cycle ? "MoveIt checks passed for full sit-to-sit cycle." : "MoveIt checks passed through folded home.");
  if (check_only) {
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
  } else if (!cycle) {
    check_start(now, file);
  }
  for (size_t i = 0; i < 6; ++i) {
    if (std::abs(now[i] - start[i]) > rad(1.5))
      throw std::runtime_error("Arm moved during countdown");
  }
  {
    // Rebase on the last measured state. Never replay a stale first sample
    // toward a stop if the unsupported arm settled during the countdown.
    path = build_path(now);
    preflight(path);
    check_home_geometry(path);
    if (bus.feedback(cal) != initial)
      throw std::runtime_error("Arm changed during final preflight");
  }
  if (stopped())
    return;
  if (cycle) bus.require_passive();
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
  auto node = std::make_shared<rclcpp::Node>("real_pick_place");
  try {
    so101::run(*node);
  } catch (const std::exception& error) {
    std::string mode;
    if (node->get_parameter("mode", mode) && (mode == "check_home" || mode == "check" || mode == "cycle_check")) {
      RCLCPP_ERROR(node->get_logger(), "%s. Read-only check failed. No motor commands sent.", error.what());
    } else
      RCLCPP_ERROR(rclcpp::get_logger("real_pick_place"),
                 "%s. No further goals. Torque may still be on.", error.what());
    result = 1;
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return result;
}
