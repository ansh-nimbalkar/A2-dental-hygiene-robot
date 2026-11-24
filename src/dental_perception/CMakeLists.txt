cmake_minimum_required(VERSION 3.8)
project(dental_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dental_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco imgcodecs)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(dental_vision src/vision.cpp)
target_compile_features(dental_vision PUBLIC cxx_std_17)
target_include_directories(dental_vision PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(dental_vision ${OpenCV_LIBRARIES})

add_executable(perception_node src/perception_node.cpp)
target_compile_features(perception_node PUBLIC cxx_std_17)
ament_target_dependencies(perception_node
  rclcpp
  rclcpp_action
  sensor_msgs
  dental_interfaces
  cv_bridge tf2_ros tf2_geometry_msgs geometry_msgs visualization_msgs std_msgs
)
target_link_libraries(perception_node dental_vision)

install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/rack_perception.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(vision_test test/vision_test.cpp)
  target_link_libraries(vision_test dental_vision)
endif()
ament_package()
