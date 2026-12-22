#include <algorithm>
#include <chrono>
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <iostream>

#include "so101_manipulation/motion.hpp"
#include "so101_manipulation/seated_check.hpp"
#include <sdf/Element.hh>

namespace so101 {
namespace sim = gz::sim;

// Runs in the Gazebo server, on simulation time. A detachable constraint
// represents the pinch. The free cube remains a dynamic DART rigid body.
class PickPlace final : public sim::System,
                        public sim::ISystemConfigure,
                        public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity& entity, const std::shared_ptr<const sdf::Element>& config,
                 sim::EntityComponentManager&, sim::EventManager&) override {
    world_ = entity;
    round_trip_ = config->HasElement("home_back") && config->Get<bool>("home_back");
    if (round_trip_) {
      // Only Gazebo reverses all the way back to the passive stop.
      initial_ = reference_estimate(returned_ticks);
      goal_ = initial_;
      Settings settings;
      settings.home_only = true;
      settings.speed = 0.45;
      path_ = depart_from_rest(initial_, settings);
      // Closing fully at the lower joint stop can lock the simulated jaw.
      // Keep the empty jaw two degrees inside the limit during this reversal.
      check_home_ = seated;
      check_home_[5] = rad(-8);
      path_.back().to = check_home_;
      const auto outbound = path_;
      path_.push_back({"verify home", 1.0, check_home_, check_home_, 0, 0, 0, true, false});
      for (auto it = outbound.rbegin(); it != outbound.rend(); ++it)
        path_.push_back({"reverse " + it->name, it->seconds, it->to, it->from,
                         0, 0, 0, true, false});
      return;
    }
    goal_ = passive_rest;
    path_ = plan(folded_entry, Settings{});
    // The original closed-jaw record is below the hardware jaw minimum.
    path_.insert(path_.begin(), Step{"leave passive rest", 2.5, passive_rest, folded_entry,
                                     0, 0, 0, true, false});
  }

  void PreUpdate(const sim::UpdateInfo& info, sim::EntityComponentManager& ecm) override {
    if (info.paused || info.dt.count() <= 0 || failed_)
      return;
    if (!ready_) {
      const sim::World world(world_);
      const sim::Model robot(world.ModelByName(ecm, "so101"));
      const sim::Model cube(world.ModelByName(ecm, "cube"));
      jaw_ = robot.LinkByName(ecm, "gripper_link");
      box_ = cube.LinkByName(ecm, "block");
      if (!box_ || !jaw_)
        return fail("Missing gripper or cube link");
      for (size_t i = 0; i < 6; ++i) {
        ids_[i] = robot.JointByName(ecm, names[i]);
        if (!ids_[i])
          return fail("Missing SO-101 joint");
        sim::Joint(ids_[i]).ResetPosition(ecm, {initial_[i]});
        sim::Joint(ids_[i]).EnablePositionCheck(ecm);
      }
      ready_ = true;
      return;
    }

    const double dt = std::chrono::duration<double>(info.dt).count();
    Pose measured{};
    for (size_t i = 0; i < 6; ++i) {
      const auto pos = sim::Joint(ids_[i]).Position(ecm);
      if (!pos || pos->empty())
        return;
      measured[i] = pos->front();
    }

    const auto center = sim::worldPose(box_, ecm).Pos();
    if (attached_)
      peak_ = std::max(peak_, center.Z());
    if (index_ < path_.size()) {
      const auto& step = path_[index_];
      if (elapsed_ == 0)
        std::cout << "[SO101] " << step.name << std::endl;
      elapsed_ += dt;
      goal_ = step.sample(elapsed_);
      if (elapsed_ >= step.seconds) {
        if (round_trip_ && step.name == "verify home") {
          for (size_t i = 0; i < 6; ++i)
            if (std::abs(measured[i] - check_home_[i]) > rad(1)) {
              stop(ecm);
              return fail("Did not reach home");
            }
          std::cout << "[SO101] Verified home" << std::endl;
        }
        // Only attach a cube actually inside the closed jaws.
        if (step.name == "grasp dwell") {
          const auto grip = sim::worldPose(jaw_, ecm);
          const auto point = grip.Pos() + grip.Rot().RotateVector({grasp_x, 0, -grasp_depth});
          const double error = point.Distance(center);
          std::cout << "[SO101] grasp error " << error << " m, jaw " << deg(measured[5]) << " deg"
                    << std::endl;
          if (error > 0.004 || std::abs(measured[5] - contact_jaw) > rad(1)) {
            stop(ecm);
            return fail("Missed grasp");
          }
          attached_ = ecm.CreateEntity();
          ecm.CreateComponent(attached_, sim::components::DetachableJoint({jaw_, box_, "fixed"}));
        }
        if (step.name == "lower") {
          std::cout << "[SO101] releasing at " << center << std::endl;
          ecm.RequestRemoveEntity(attached_);
          attached_ = sim::kNullEntity;
        }
        elapsed_ = 0;
        ++index_;
      }
    } else if (!reported_ && (elapsed_ += dt) >= 0.4) {
      if (round_trip_) {
        for (size_t i = 0; i < 6; ++i)
          std::cout << "[SO101] " << names[i] << " goal " << deg(goal_[i]) << " measured "
                    << deg(measured[i]) << " expected " << deg(initial_[i]) << std::endl;
        stop(ecm);
        reported_ = true;
        for (size_t i = 0; i < 6; ++i)
          if (std::abs(measured[i] - initial_[i]) > rad(1))
            return fail("Did not return to recorded rest");
        std::cout << "[SO101] PASS: recorded rest to home and back" << std::endl;
        return;
      }
      for (size_t i = 0; i < 6; ++i) {
        if (std::abs(measured[i] - seated[i]) > rad(1)) {
          stop(ecm);
          return fail("Arm did not settle at the seated pose");
        }
      }
      reported_ = true;
      const gz::math::Vector3d target(pan_x + radius * std::cos(right), -radius * std::sin(right),
                                      0.0125);
      std::cout << "[SO101] peak z " << peak_ << " m, final cube xyz " << center << " m"
                << std::endl;
      if (peak_ < 0.050 || center.Distance(target) > 0.005) {
        stop(ecm);
        return fail("Cube lift or final position failed");
      }
      std::cout << "[SO101] PASS: cube lifted and placed" << std::endl;
    }

    for (size_t i = 0; i < 6; ++i) {
      // DART velocity servos, using the measured angle each physics tick.
      const double v = std::clamp(80.0 * (goal_[i] - measured[i]), -1.2, 1.2);
      sim::Joint(ids_[i]).SetVelocity(ecm, {v});
    }
  }

 private:
  void stop(sim::EntityComponentManager& ecm) {
    for (auto id : ids_) sim::Joint(id).SetVelocity(ecm, {0.0});
  }
  void fail(const char* reason) {
    failed_ = true;
    std::cerr << "[SO101] FAIL: " << reason << std::endl;
  }

  sim::Entity world_{}, jaw_{}, box_{}, attached_{};
  std::array<sim::Entity, 6> ids_{};
  std::vector<Step> path_;
  Pose goal_{};
  Pose initial_ = passive_rest;
  Pose check_home_ = seated;
  bool round_trip_ = false;
  size_t index_ = 0;
  double elapsed_ = 0, peak_ = 0;
  bool ready_ = false, failed_ = false, reported_ = false;
};
}  // namespace so101

GZ_ADD_PLUGIN(so101::PickPlace, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
