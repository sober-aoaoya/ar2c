cmake_minimum_required(VERSION 3.8)
project(lightarm_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes urdf config mujoco
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
