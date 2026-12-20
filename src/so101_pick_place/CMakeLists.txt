cmake_minimum_required(VERSION 3.16)
project(so101_pick_place LANGUAGES CXX)

option(BUILD_SIM "Build the Gazebo Harmonic system plugin" ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(motion STATIC src/motion.cpp)
target_include_directories(motion PUBLIC include)
set_target_properties(motion PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(real_pick_place src/real_pick_place.cpp src/feetech.cpp)
ament_target_dependencies(real_pick_place rclcpp sensor_msgs)
target_link_libraries(real_pick_place motion yaml-cpp::yaml-cpp)
add_executable(real_pick_place_test src/real_pick_place_test.cpp src/feetech.cpp)
ament_target_dependencies(real_pick_place_test rclcpp)
target_link_libraries(real_pick_place_test motion yaml-cpp::yaml-cpp)
install(TARGETS real_pick_place real_pick_place_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_SIM)
  find_package(gz_sim_vendor REQUIRED)
  find_package(gz_plugin_vendor REQUIRED)
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)
  add_library(sim_pick_place SHARED src/sim_pick_place.cpp)
  target_link_libraries(sim_pick_place PRIVATE
    motion gz-sim8::gz-sim8 gz-plugin2::register)
  install(TARGETS sim_pick_place LIBRARY DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY launch config urdf worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES LICENSE NOTICE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(motion_test test/motion_test.cpp)
  target_link_libraries(motion_test motion)
  add_test(NAME motion COMMAND motion_test)
  add_test(NAME description COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/check_urdf.py $<TARGET_FILE:motion_test>)
  add_test(NAME fake_bus COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/fake_bus.py $<TARGET_FILE:real_pick_place>)
  add_test(NAME abort_keys COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/fake_bus.py $<TARGET_FILE:real_pick_place> --keys)
  set_tests_properties(fake_bus abort_keys PROPERTIES TIMEOUT 150)
endif()

ament_package()
