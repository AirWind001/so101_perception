cmake_minimum_required(VERSION 3.22)
project(my_moveit_config)

find_package(ament_cmake REQUIRED)

set(CMAKE_CXX_STANDARD 17)
find_package(ament_index_cpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdf REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rviz_common REQUIRED)
add_executable(plan_view src/plan_view.cpp)
target_link_libraries(plan_view rviz_common::rviz_common Qt5::Widgets)
install(TARGETS plan_view DESTINATION lib/${PROJECT_NAME})

add_library(so101_default_ptp SHARED src/default_ptp.cpp)
ament_target_dependencies(so101_default_ptp moveit_core moveit_msgs pluginlib rclcpp)
pluginlib_export_plugin_description_file(moveit_core default_ptp.xml)
install(TARGETS so101_default_ptp LIBRARY DESTINATION lib)

add_library(so101_geometry SHARED src/geometry.cpp)
target_include_directories(so101_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(so101_geometry moveit_core moveit_msgs shape_msgs urdf srdfdom ament_index_cpp)
install(TARGETS so101_geometry EXPORT export_geometry LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_geometry HAS_LIBRARY_TARGET)
ament_export_dependencies(moveit_core moveit_msgs shape_msgs urdf srdfdom ament_index_cpp)


if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config urdf worlds DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
