cmake_minimum_required(VERSION 3.8)
project(dental_workcell)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(workcell_node
  src/workcell_node.cpp
)

target_compile_features(workcell_node PUBLIC cxx_std_17)

ament_target_dependencies(workcell_node
  rclcpp
  geometry_msgs
  shape_msgs
  moveit_msgs
  moveit_ros_planning_interface
)

install(
  TARGETS workcell_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
