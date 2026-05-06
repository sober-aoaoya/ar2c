#ifndef MUJOCO_ROS2_CONTROL__MUJOCO_ROS2_CONTROL_HPP_
#define MUJOCO_ROS2_CONTROL__MUJOCO_ROS2_CONTROL_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "mit_motor_msgs/msg/mit_joint_command_array.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"

namespace mujoco_ros2_control
{

class MujocoSystemInterface : public hardware_interface::SystemInterface
{
public:
  using MITCmd = mit_motor_msgs::msg::MITJointCommand;
  using MITCmdArray = mit_motor_msgs::msg::MITJointCommandArray;
  using DynState = control_msgs::msg::DynamicJointState;

  RCLCPP_SHARED_PTR_DEFINITIONS(MujocoSystemInterface)

  MujocoSystemInterface() = default;
  ~MujocoSystemInterface() override = default;

  MujocoSystemInterface(const MujocoSystemInterface &) = delete;
  MujocoSystemInterface(MujocoSystemInterface &&) = delete;
  MujocoSystemInterface & operator=(const MujocoSystemInterface &) = delete;
  MujocoSystemInterface & operator=(MujocoSystemInterface &&) = delete;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & hardware_info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

private:
  void start_ros();
  void stop_ros();
  void apply_fallback_state_update(double dt);
  void saturate_commands();

  std::string param_or(const std::string & key, const std::string & fallback) const;
  std::vector<double> parse_double_list(const std::string & raw) const;
  std::vector<double> get_double_param_list(
    const std::string & key,
    const std::vector<double> & fallback,
    std::size_t target_size) const;
  double get_double_param(const std::string & key, double fallback) const;
  bool get_bool_param(const std::string & key, bool fallback) const;
  static std::pair<std::string, std::string> split_interface(const std::string & value);
  static std::string to_lower(std::string value);

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread spin_thread_;
  std::atomic<bool> spinning_{false};
  std::atomic<bool> active_{false};
  bool ros_started_{false};
  bool use_internal_state_fallback_{true};
  double fallback_position_gain_{10.0};

  rclcpp::Subscription<DynState>::SharedPtr rt_dyn_state_sub_;
  rclcpp::Publisher<MITCmdArray>::SharedPtr cmd_pub_;
  realtime_tools::RealtimeBuffer<DynState::SharedPtr> rt_state_;

  std::unordered_map<std::string, std::size_t> joint_index_map_;

  std::vector<double> state_pos_;
  std::vector<double> state_vel_;
  std::vector<double> state_eff_;
  std::vector<double> cmd_pos_;
  std::vector<double> cmd_vel_;
  std::vector<double> cmd_eff_;
  std::vector<double> cmd_kp_;
  std::vector<double> cmd_kd_;
  std::vector<double> default_kp_;
  std::vector<double> default_kd_;
  std::vector<double> torque_limit_;
  std::vector<double> velocity_limit_;

  rclcpp::Logger logger_{rclcpp::get_logger("mujoco_ros2_control")};
};

}  // namespace mujoco_ros2_control

#endif  // MUJOCO_ROS2_CONTROL__MUJOCO_ROS2_CONTROL_HPP_
