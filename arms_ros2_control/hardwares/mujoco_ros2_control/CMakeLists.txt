cmake_minimum_required(VERSION 3.8)
project(mujoco_ros2_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(arms_ros2_control_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(mit_motor_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/mujoco_ros2_control.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  control_msgs
  hardware_interface
  mit_motor_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)

add_executable(native_to_mit_adapter_node
  src/native_to_mit_adapter_node.cpp
)

ament_target_dependencies(native_to_mit_adapter_node
  rclcpp
  arms_ros2_control_msgs
  mit_motor_msgs
)

pluginlib_export_plugin_description_file(
  hardware_interface
  mujoco_ros2_control.xml
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS native_to_mit_adapter_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES mujoco_ros2_control.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  arms_ros2_control_msgs
  control_msgs
  hardware_interface
  mit_motor_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)

ament_package()
