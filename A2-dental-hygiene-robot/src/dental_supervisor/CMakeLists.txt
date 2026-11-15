cmake_minimum_required(VERSION 3.8)
project(dental_supervisor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(dental_interfaces REQUIRED)

add_executable(supervisor_node src/supervisor_node.cpp)
target_compile_features(supervisor_node PUBLIC cxx_std_17)
ament_target_dependencies(supervisor_node
  rclcpp
  rclcpp_action
  dental_interfaces
)

install(TARGETS supervisor_node DESTINATION lib/${PROJECT_NAME})
ament_package()
