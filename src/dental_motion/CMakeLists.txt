
cmake_minimum_required(VERSION 3.8)
project(dental_motion)

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

# Project interfaces
find_package(dental_interfaces REQUIRED)

# Motion planning dependencies
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Motion planning node
add_executable(motion_node
  src/motion_node.cpp
  src/brushing_motion.cpp
)

target_compile_features(motion_node PUBLIC cxx_std_17)

ament_target_dependencies(motion_node
  rclcpp
  rclcpp_action
  dental_interfaces
  geometry_msgs
  moveit_msgs
  moveit_ros_planning_interface
  controller_manager_msgs
  moveit_core
  tf2_ros
  tf2
  std_msgs
  std_srvs
  visualization_msgs
)

install(
  TARGETS motion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(joint_motion_test test/joint_motion_test.cpp)
  target_compile_features(joint_motion_test PUBLIC cxx_std_17)
  target_include_directories(joint_motion_test PRIVATE src)
  ament_add_gtest(brushing_checks_test test/brushing_checks_test.cpp)
  target_compile_features(brushing_checks_test PUBLIC cxx_std_17)
  target_include_directories(brushing_checks_test PRIVATE src)
  ament_target_dependencies(brushing_checks_test moveit_core)
  ament_add_gtest(view_pose_test test/view_pose_test.cpp)
  target_compile_features(view_pose_test PUBLIC cxx_std_17)
  target_include_directories(view_pose_test PRIVATE src)
  ament_target_dependencies(view_pose_test moveit_core)
endif()

ament_package()
