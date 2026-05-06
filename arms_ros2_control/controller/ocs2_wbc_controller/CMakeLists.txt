cmake_minimum_required(VERSION 3.14)
project(ocs2_wbc_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---- Dependencies --------------------------------------------------------
set(CONTROLLER_DEPS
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
  qpoases_colcon
)

find_package(ament_cmake  REQUIRED)
find_package(Eigen3       REQUIRED)
find_package(qpoases_colcon REQUIRED)

foreach(dep IN ITEMS ${CONTROLLER_DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# ---- Library -------------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/interface/ArmModelAdapter.cpp
  src/wbc/WBCBase.cpp
  src/wbc/WBCArm.cpp
  src/wbc/DynamicsProjection.cpp
  src/utils/SafetyChecker.cpp
  src/control/CtrlComponent.cpp
  src/FSM/StateHome.cpp
  src/FSM/StateHold.cpp
  src/FSM/StateWork.cpp
  src/FSM/StateWBC.cpp
  src/Ocs2WbcController.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  PRIVATE
    src
)

ament_target_dependencies(${PROJECT_NAME} ${CONTROLLER_DEPS})

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  pinocchio::pinocchio
  ${qpoases_colcon_LIBRARIES}
)

pluginlib_export_plugin_description_file(controller_interface ocs2_wbc_controller.xml)

# ---- Install -------------------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT  export_${PROJECT_NAME}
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
    scripts/wbc_task_demo.py
    scripts/wbc_trace_mit_arm_state.py
  DESTINATION lib/${PROJECT_NAME}
)

# ---- Export --------------------------------------------------------------
ament_export_dependencies(${CONTROLLER_DEPS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
