# 问题清单与应对方案

- RaiSim 缺失导致构建失败（ ocs2\_raisim\_core ）
  - 现象： find\_package(raisim) 找不到 raisimConfig.cmake 。
  - 应对：你不需要该示例，已通过 COLCON\_IGNORE 跳过相关包；同时修过该包 CMake 路径写法（ \~ 改为 $ENV{HOME} ）以避免后续误判。
  - 备选：若未来启用，安装 RaiSim 并设置 raisim\_DIR 或 CMAKE\_PREFIX\_PATH 。
- ONNX Runtime 缺失导致构建失败（ ocs2\_mpcnet\_core ）
  - 现象： find\_package(onnxruntime) 找不到 onnxruntimeConfig.cmake 。
  - 应对：你不需要 mpcnet 示例，已整体跳过 mpcnet 相关包。
  - 备选：若未来启用，安装 onnxruntime 并设置 onnxruntime\_DIR 或 CMAKE\_PREFIX\_PATH 。
- adaptive\_gripper\_controller 与 ROS2 Humble 接口不匹配
  - 现象： LoanedStateInterface 无 get\_optional() ； set\_value() 返回 void 导致 if (!set\_value(...)) 报错。
  - 应对：已改为 get\_value() ，并改为直接调用 set\_value(...) 不做布尔判断。
- arms\_controller\_common / ocs2\_arm\_controller 全局接口不匹配
  - 现象：大量 get\_optional() 与 std::ignore = ...set\_value(...) 报错。
  - 应对：已全局替换为 Humble 兼容写法（ get\_value() + 直接 set\_value(...) ）。
- planning::TrajectoryParameter 未声明
  - 现象：在未启用 lina\_planning 时，声明/定义仍暴露 planning::... 类型导致编译报错。
  - 应对：已给 JointTrajectoryManager 相关声明与实现加 #ifdef HAS\_LINA\_PLANNING 保护。
  - 结果：无 lina\_planning 时不会再因该类型直接炸编译。
- gz\_ros2\_control 插件宏报错
  - 现象： GZ\_ADD\_PLUGIN\_ALIAS/IGNITION\_ADD\_PLUGIN\_ALIAS 兼容性问题持续。
  - 应对：不使用 Gazebo，已直接跳过整个 gz\_ros2\_control 包。
- colcon override 警告
  - 现象： ocs2\_oc / ocs2\_python\_interface / ocs2\_ros\_interfaces 提示 underlay 覆盖风险。
  - 应对：这是警告非错误；如你确认覆盖，可使用：
    - \--allow-overriding ocs2\_oc ocs2\_python\_interface ocs2\_ros\_interfaces

# 当前已被 colcon 忽略的包

- gz\_ros2\_control
- ocs2\_raisim\_core
- ocs2\_legged\_robot\_raisim
- ocs2\_mpcnet\_core
- ocs2\_legged\_robot\_mpcnet
- ocs2\_ballbot\_mpcnet

