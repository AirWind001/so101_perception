#include "so101_hardware/joints.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <srdfdom/model.h>
#include <urdf/model.h>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <mutex>
#include <stdexcept>

namespace so101 {
namespace {
std::unique_ptr<planning_scene::PlanningScene> make_scene() {
  const auto share = ament_index_cpp::get_package_share_directory("moveit_config");
  auto model = std::make_shared<urdf::Model>();
  auto semantics = std::make_shared<srdf::Model>();
  if (!model->initFile(ament_index_cpp::get_package_share_directory("so101_description") + "/urdf/so101_moveit.urdf") ||
      !semantics->initFile(*model, share + "/config/so101_new_calib.srdf"))
    throw std::runtime_error("Cannot load the MoveIt model");
  auto scene = std::make_unique<planning_scene::PlanningScene>(model, semantics);
  for (const auto& link : model->links_) {
    const auto* loaded = scene->getRobotModel()->getLinkModel(link.first);
    if (!loaded || loaded->getShapes().size() != link.second->collision_array.size())
      throw std::runtime_error("Missing MoveIt geometry for " + link.first);
  }
  moveit_msgs::msg::CollisionObject table;
  table.header.frame_id = "base_link";
  table.id = "table";
  table.pose.orientation.w = 1.0;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {1.5, 1.5, 0.05};
  table.primitives.push_back(box);
  geometry_msgs::msg::Pose center;
  center.orientation.w = 1;
  // Model surface at -2.4 mm. Allow 0.1 mm numerical separation at the fixed mount.
  center.position.z = -0.0275;
  table.primitive_poses.push_back(center);
  if (!scene->processCollisionObjectMsg(table))
    throw std::runtime_error("Cannot add tabletop to MoveIt");
  return scene;
}
}  // namespace

// Evaluate the calibrated pose against the model and fixed table.
std::string geometry_error(const Pose& q) {
  // Activation and controller updates run on different threads. Build once
  // during preflight and reuse the scene without reloading meshes in write().
  static const auto scene = make_scene();
  static std::mutex scene_mutex;
  const std::lock_guard<std::mutex> lock(scene_mutex);
  auto& state = scene->getCurrentStateNonConst();
  for (size_t i = 0; i < q.size(); ++i)
    state.setVariablePosition(names[i], q[i]);
  state.update();
  if (!state.satisfiesBounds(1e-6)) return "MoveIt joint limit";
  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 64;
  request.max_contacts_per_pair = 16;
  collision_detection::CollisionResult result;
  scene->checkCollision(request, result, state);
  if (!result.collision) return {};
  std::ostringstream reason;
  reason << "MoveIt contact";
  for (const auto& item : result.contacts) {
    double penetration = 0;
    for (const auto& c : item.second)
      penetration = std::max(penetration, std::abs(c.depth) * 1000);
    reason << " " << item.first.first << "/" << item.first.second
           << " (" << std::round(penetration * 1000) / 1000 << " mm)";
  }
  return reason.str();
}

}  // namespace so101
