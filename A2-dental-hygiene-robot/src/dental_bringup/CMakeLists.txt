cmake_minimum_required(VERSION 3.8)
project(dental_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "__pycache__" EXCLUDE)
ament_package()
