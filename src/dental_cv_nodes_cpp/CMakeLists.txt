cmake_minimum_required(VERSION 3.8)
project(dental_cv_nodes_cpp)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco imgcodecs)

include_directories(include ${OpenCV_INCLUDE_DIRS})

add_library(dental_cv_vision src/vision.cpp)
target_link_libraries(dental_cv_vision ${OpenCV_LIBS})

add_executable(overhead_marker_node src/overhead_marker_node.cpp)
ament_target_dependencies(overhead_marker_node rclcpp sensor_msgs std_msgs cv_bridge)
target_link_libraries(overhead_marker_node dental_cv_vision ${OpenCV_LIBS})

add_executable(rgbd_blemish_node src/rgbd_blemish_node.cpp)
ament_target_dependencies(rgbd_blemish_node rclcpp sensor_msgs std_msgs cv_bridge)
target_link_libraries(rgbd_blemish_node dental_cv_vision ${OpenCV_LIBS})

add_executable(aruco_photo_test src/aruco_photo_test.cpp)
target_link_libraries(aruco_photo_test dental_cv_vision ${OpenCV_LIBS})

install(TARGETS overhead_marker_node rgbd_blemish_node aruco_photo_test
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS dental_cv_vision ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
