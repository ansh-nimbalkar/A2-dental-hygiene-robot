cmake_minimum_required(VERSION 3.8)
project(dental_supervisor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(dental_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(supervisor_node src/supervisor_node.cpp)
target_compile_features(supervisor_node PUBLIC cxx_std_17)
ament_target_dependencies(supervisor_node
  rclcpp
  rclcpp_action
  dental_interfaces
  tf2_ros tf2_geometry_msgs std_srvs std_msgs geometry_msgs
)

install(TARGETS supervisor_node DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(cycle_rearm_test test/cycle_rearm_test.cpp)
  target_compile_features(cycle_rearm_test PUBLIC cxx_std_17)
  target_include_directories(cycle_rearm_test PRIVATE src)
endif()
ament_package()
