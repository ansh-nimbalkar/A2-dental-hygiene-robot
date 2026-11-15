cmake_minimum_required(VERSION 3.8)
project(dental_motion)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(dental_interfaces REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(motion_node src/motion_node.cpp)
target_compile_features(motion_node PUBLIC cxx_std_17)

ament_target_dependencies(motion_node
  rclcpp
  rclcpp_action
  dental_interfaces
  moveit_ros_planning_interface
)

install(TARGETS motion_node DESTINATION lib/${PROJECT_NAME})
ament_package()