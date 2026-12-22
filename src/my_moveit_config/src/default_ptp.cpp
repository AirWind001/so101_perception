#include <moveit/planning_interface/planning_request_adapter.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <cmath>

namespace so101 {
class DefaultPTP : public planning_interface::PlanningRequestAdapter {
public:
  std::string getDescription() const override { return "Use PTP for empty planner IDs and limit arm speed"; }
  moveit::core::MoveItErrorCode adapt(const planning_scene::PlanningSceneConstPtr&,
                                     planning_interface::MotionPlanRequest& req) const override {
    if (req.planner_id.empty()) req.planner_id = "PTP";
    auto limit = [](double x, double cap) {
      return std::isfinite(x) && x > 0 ? std::min(x, cap) : cap;
    };
    req.max_velocity_scaling_factor = limit(req.max_velocity_scaling_factor, .010);
    req.max_acceleration_scaling_factor = limit(req.max_acceleration_scaling_factor, .1);
    return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
  }
};
}
PLUGINLIB_EXPORT_CLASS(so101::DefaultPTP, planning_interface::PlanningRequestAdapter)
