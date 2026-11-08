cmake_minimum_required(VERSION 3.8)
project(dental_description)

find_package(ament_cmake REQUIRED)

# Reusable workcell mesh assets.
install(
  DIRECTORY meshes/
  DESTINATION share/${PROJECT_NAME}/meshes
)

# Workcell configuration profiles.
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
