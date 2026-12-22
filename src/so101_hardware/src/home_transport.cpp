#include "so101_hardware/arm_transport.hpp"
#include "so101_hardware/feetech.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>

namespace so101 {
class HomeTransport final : public so101_hardware::ArmTransport {
  using Clock = std::chrono::steady_clock;
  std::unique_ptr<Bus> bus_;
  Calibration cal_{};
  Ticks ticks_{}, first_{}, sent_{};
  Pose start_{}, last_{}, measured_{};
  Clock::time_point stamp_{}, last_write_{};
  bool shuttle_ = false, returning_ = false;
  Pose from_{}, to_{};
  bool armed_ = false, fresh_ = false;
  // Restrict the backend to the approved five-axis PTP segment only.
  // A change to the SRDF home requires revalidating this gate.
  const Pose home_{0, -.785, .785, .785, 0, 0};
  void check_geometry(const Pose& q) {
    validate(q);
    encode(cal_, q);
    const auto issue = geometry_error(q);
    if (!issue.empty()) throw std::runtime_error("Home preflight: " + issue);
  }

public:
  void open(const std::string& port, const std::string& filename,
            const std::string& mode) override {
    const auto path = std::filesystem::canonical(port).string();
    shuttle_ = mode == "virtual_shuttle" || mode == "physical_shuttle";
    if (mode == "virtual" || mode == "virtual_shuttle") {
      if (path.rfind("/dev/pts/", 0) != 0 || path != port)
        throw std::runtime_error("Virtual servo mode requires a pseudo-terminal");
    } else if ((mode != "physical_home" && mode != "physical_shuttle") || path != "/dev/ttyACM0") {
      throw std::runtime_error("Unrecognized home transport or port");
    }
    cal_ = load_calibration(filename, Pose{});
    bus_ = std::make_unique<Bus>(path);
    bus_->inspect(cal_);
    bus_->require_passive();
  }

  Pose read() override {
    fresh_ = false;
    const auto read_start=Clock::now();
    ticks_ = bus_->feedback(cal_);
    if (Clock::now()-read_start >= std::chrono::milliseconds(80))
      throw std::runtime_error("Feedback acquisition exceeded 80 ms");
    measured_ = decode(cal_, ticks_);
    validate(measured_);
    stamp_ = Clock::now();
    fresh_ = true;
    return measured_;
  }

  void activate() override {
    if (armed_) throw std::runtime_error("Restart with passive motors before reactivation");
    bus_->require_passive();
    start_ = last_ = read();
    first_ = sent_ = ticks_;
    check_sit_start(first_);
    from_ = start_;
    to_ = home_;
    if (encode(cal_, sitting_pose) != sitting_ticks)
      throw std::runtime_error("Sit calibration changed");
    for (int k = 0; k <= 360; ++k) {
      Pose q = start_;
      for (size_t i = 0; i < 5; ++i)
        q[i] += (home_[i] - q[i]) * k / 360.;
      check_geometry(q);
      check_geometry(decode(cal_, encode(cal_, q)));
      if (shuttle_) {
        for (size_t i=0; i<5; ++i)
          q[i] = sitting_pose[i] + (home_[i]-sitting_pose[i])*k/360.;
        check_geometry(q);
        check_geometry(decode(cal_, encode(cal_, q)));
      }
    }
    read();
    for (size_t i = 0; i < 6; ++i)
      if (std::abs(first_[i] - ticks_[i]) > 2)
        throw std::runtime_error("Unstable home start");
    fresh_ = false;
  }

  void send(const Pose& cmd, double period) override {
    const auto now = Clock::now();
    if (!fresh_ || now - stamp_ > std::chrono::milliseconds(80))
      throw std::runtime_error("No fresh feedback");
    fresh_ = false;
    // ros2_control reports the interval before the current read. Use the
    // measured update interval to account for a slow read in this cycle.
    const double elapsed = std::chrono::duration<double>(now-last_write_).count();
    if (!std::isfinite(period) || period <= 0 || period > .1 ||
        (armed_ && (elapsed<=0 || elapsed>.1)))
      throw std::runtime_error("Controller cycle missed");
    const double dt = armed_ ? elapsed : period;
    const double step_limit = std::min(.6,12.*dt+.035);
    Pose q = cmd;
    q[5] = start_[5];
    validate(q);
    const auto goal = encode(cal_, q);
    // Switch on departure, never on a repeated hold or the last tiny forward
    // increment. SRDF radians and rounded degree constants differ by <5e-8 rad.
    // Require the previous goal registers to match the endpoint exactly.
    if (shuttle_ && armed_) {
      const bool reversing = (q[1]-last_[1])*(to_[1]-from_[1]) < 0;
      bool reached = reversing;
      for (size_t i=0; i<5 && reached; ++i)
        reached = std::abs(last_[i]-to_[i]) <= 1e-7;
      if (reached) {
        auto endpoint = to_;
        endpoint[5] = start_[5];
        if (encode(cal_, endpoint) != sent_)
          throw std::runtime_error("Reversal before commanded endpoint");
        returning_ = !returning_;
        from_ = to_;
        to_ = returning_ ? sitting_pose : home_;
      }
    }
    const double progress = (q[1] - from_[1]) / (to_[1] - from_[1]);
    if (!std::isfinite(progress) || progress < -.0001 || progress > 1.0001)
      throw std::runtime_error("Command outside home segment");
    for (size_t i = 0; i < 6; ++i) {
      if (!armed_ && std::abs(ticks_[i]-first_[i]) > 2)
        throw std::runtime_error("Moved since preflight");
      if (std::abs(ticks_[i]-sent_[i]) > 34)
        throw std::runtime_error("Tracking error above 3 degrees");
      if (i == 5) continue;
      const double expected = from_[i] + progress * (to_[i]-from_[i]);
      if (std::abs(q[i]-expected) > rad(.12) ||
          std::abs(q[i]-last_[i]) > rad(step_limit) ||
          (q[i]-last_[i])*(to_[i]-from_[i]) < -1e-7)
        throw std::runtime_error(std::string("Non-PTP command or abrupt change: ")+names[i]+
            " delta_deg="+std::to_string(deg(q[i]-last_[i]))+
            " path_error_deg="+std::to_string(deg(q[i]-expected))+
            " period="+std::to_string(period)+" elapsed="+std::to_string(dt)+
            " step_limit_deg="+std::to_string(step_limit));
    }
    if (goal != sent_) {
      check_geometry(q);
      if (shuttle_) check_geometry(decode(cal_,goal));
      if (!armed_) {
        bus_->require_passive();
        if (bus_->feedback(cal_) != ticks_)
          throw std::runtime_error("Position changed before hold");
        bus_->arm(cal_, ticks_);
        armed_ = true;
      }
      bus_->command(goal);
      sent_ = goal;
    }
    last_ = q;
    last_write_ = Clock::now();
  }
};
}
namespace so101_hardware {
std::unique_ptr<ArmTransport> make_home_transport() {
  return std::make_unique<so101::HomeTransport>();
}
}  // namespace so101_hardware
