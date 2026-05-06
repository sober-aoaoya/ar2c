cmake_minimum_required(VERSION 3.14)
project(ee_6d_track_controller)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CONTROLLER_INCLUDE_DEPENDS
  pluginlib
  rcpputils
  controller_interface
  std_msgs
  geometry_msgs
  visualization_msgs
  urdf
  urdfdom
  pinocchio
  arms_controller_common
  arms_ros2_control_msgs
)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
foreach (Dependency IN ITEMS ${CONTROLLER_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach ()

add_library(${PROJECT_NAME} SHARED
  src/Ee6DTrackController.cpp
  src/control/CtrlComponent.cpp
  src/FSM/StateHome.cpp
  src/FSM/StateHold.cpp
  src/FSM/StateWork.cpp
  src/FSM/StateTrack6D.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  PRIVATE
    src
)

ament_target_dependencies(${PROJECT_NAME}
  ${CONTROLLER_INCLUDE_DEPENDS}
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  pinocchio::pinocchio
)

pluginlib_export_plugin_description_file(controller_interface ee_6d_track_controller.xml)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

install(
  PROGRAMS
    scripts/demo_line.py
    scripts/analyze_demo_line_results.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(${CONTROLLER_INCLUDE_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
