cmake_minimum_required(VERSION 3.8)
project(z1_ros2_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

include(FetchContent)
FetchContent_Declare(
  z1_sdk
  URL https://github.com/unitreerobotics/z1_sdk/archive/refs/heads/master.zip
)
FetchContent_GetProperties(z1_sdk)
if(NOT z1_sdk_POPULATED)
  FetchContent_Populate(z1_sdk)
endif()

set(Z1_SDK_PATH ${z1_sdk_SOURCE_DIR})
set(Z1_SDK_LIB ${Z1_SDK_PATH}/lib/libZ1_SDK_${CMAKE_SYSTEM_PROCESSOR}.so)

add_library(unitree_z1_sdk SHARED IMPORTED GLOBAL)
set_target_properties(unitree_z1_sdk PROPERTIES IMPORTED_LOCATION ${Z1_SDK_LIB})
target_include_directories(unitree_z1_sdk INTERFACE ${Z1_SDK_PATH}/include)

add_library(${PROJECT_NAME} SHARED src/z1_hardware_interface.cpp)
target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen unitree_z1_sdk)
ament_target_dependencies(${PROJECT_NAME} hardware_interface pluginlib rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface z1_ros2_control.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES z1_ros2_control.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS ${Z1_SDK_LIB}
  DESTINATION lib
)

install(
  DIRECTORY config scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
