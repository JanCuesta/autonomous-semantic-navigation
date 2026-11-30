cmake_minimum_required(VERSION 3.8)
project(asn_safety)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(safety_gate_node src/safety_gate_node.cpp)
target_include_directories(safety_gate_node PRIVATE include)
ament_target_dependencies(safety_gate_node
  diagnostic_msgs geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs std_srvs)

add_executable(nav2_heartbeat_node src/nav2_heartbeat_node.cpp)
ament_target_dependencies(nav2_heartbeat_node lifecycle_msgs rclcpp std_msgs)

install(TARGETS safety_gate_node nav2_heartbeat_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_gate_core test/test_gate_core.cpp)
  target_include_directories(test_gate_core PRIVATE include)
  add_launch_test(test/test_shadow_gate.launch.py TIMEOUT 30)
endif()

ament_package()
