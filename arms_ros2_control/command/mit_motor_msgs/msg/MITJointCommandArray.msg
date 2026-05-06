# MIT 关节命令数组消息
# 包含多个关节的命令和时间戳
#
# 使用场景：
# - 同时控制多个关节
# - 与控制器进行通信

builtin_interfaces/Time stamp           # 时间戳
mit_motor_msgs/MITJointCommand[] commands  # 关节命令数组
