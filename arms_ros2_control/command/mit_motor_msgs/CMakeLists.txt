# MIT 电机控制消息包 - CMakeLists.txt
# 功能：生成 ROS2 消息接口

cmake_minimum_required(VERSION 3.8)
project(mit_motor_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 生成消息接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MITJointCommand.msg"       # 单个关节命令
  "msg/MITJointCommandArray.msg"  # 关节命令数组
  DEPENDENCIES builtin_interfaces  # 依赖内置接口
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
