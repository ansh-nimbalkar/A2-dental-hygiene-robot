cmake_minimum_required(VERSION 3.8)
project(dental_perception)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dental_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)


add_executable(perception_node src/perception_node.cpp)
target_compile_features(perception_node PUBLIC cxx_std_17)
ament_target_dependencies(perception_node
  rclcpp
  rclcpp_action
  sensor_msgs
  geometry_msgs
  dental_interfaces
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(perception_node ${OpenCV_LIBS})

install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})
ament_package()
