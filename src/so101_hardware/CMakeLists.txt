cmake_minimum_required(VERSION 3.16)

project(so101_hardware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================================================
# Dependencies
# ============================================================

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_package(nlohmann_json REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(so101_bus SHARED src/feetech.cpp)
target_include_directories(so101_bus PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(so101_bus ament_index_cpp)
target_link_libraries(so101_bus nlohmann_json::nlohmann_json yaml-cpp::yaml-cpp)
add_library(so101_geometry SHARED src/geometry.cpp)
target_include_directories(so101_geometry PRIVATE include)
ament_target_dependencies(so101_geometry ament_index_cpp moveit_core moveit_msgs shape_msgs srdfdom urdf)
add_executable(return_sit src/return_sit.cpp)
ament_target_dependencies(return_sit rclcpp)
target_link_libraries(return_sit so101_bus so101_geometry)
install(TARGETS return_sit DESTINATION lib/${PROJECT_NAME})


# ============================================================
# Hardware interface
# ============================================================

add_library(${PROJECT_NAME} SHARED
  src/so101_hardware.cpp
  src/home_transport.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

target_link_libraries(${PROJECT_NAME}
  so101_bus so101_geometry
  nlohmann_json::nlohmann_json
)

# ============================================================
# Register hardware plugin
# ============================================================

pluginlib_export_plugin_description_file(
  hardware_interface
  so101_hardware.xml
)

# ============================================================
# Standalone motor diagnostic
# ============================================================

add_executable(check_motors
  src/check_motors.cpp
)

target_include_directories(check_motors
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(check_motors
  nlohmann_json::nlohmann_json
)

# ============================================================
# Installation
# ============================================================

install(
  TARGETS ${PROJECT_NAME} so101_bus so101_geometry
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS check_motors
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/mirror_positions.py scripts/camera_tf.py DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY
    config
    launch
    urdf
  DESTINATION share/${PROJECT_NAME}
)

# ============================================================
# Export dependencies
# ============================================================

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  moveit_core moveit_msgs shape_msgs srdfdom urdf
  ament_index_cpp yaml_cpp_vendor yaml-cpp
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  nlohmann_json
)

ament_package()
