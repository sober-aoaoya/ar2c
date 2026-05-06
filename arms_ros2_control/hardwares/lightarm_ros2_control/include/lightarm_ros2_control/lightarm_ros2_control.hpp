#ifndef LIGHTARM_ROS2_CONTROL__LIGHTARM_ROS2_CONTROL_HPP_
#define LIGHTARM_ROS2_CONTROL__LIGHTARM_ROS2_CONTROL_HPP_

#include <array>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "mit_motor_msgs/msg/mit_joint_command_array.hpp"
#include "openarm/can/socket/openarm.hpp"
#include "openarm/damiao_motor/dm_motor_constants.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace lightarm_ros2_control
{

class LightarmHardwareInterface : public hardware_interface::SystemInterface
{
public:
  using MITCmd = mit_motor_msgs::msg::MITJointCommand;
  using MITCmdArray = mit_motor_msgs::msg::MITJointCommandArray;

  LightarmHardwareInterface() = default;
  ~LightarmHardwareInterface() override = default;

  LightarmHardwareInterface(const LightarmHardwareInterface &) = delete;
  LightarmHardwareInterface(LightarmHardwareInterface &&) = delete;
  LightarmHardwareInterface & operator=(const LightarmHardwareInterface &) = delete;
  LightarmHardwareInterface & operator=(LightarmHardwareInterface &&) = delete;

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
  static constexpr std::size_t kArmJointCount = 6;

  std::string param_or(const std::string & key, const std::string & fallback) const;
  bool bool_param_or(const std::string & key, bool fallback) const;
  int int_param_or(const std::string & key, int fallback) const;
  std::vector<std::string> split_csv(const std::string & value) const;
  std::vector<double> parse_double_list(const std::string & value) const;
  std::vector<uint32_t> parse_u32_list(const std::string & value) const;
  std::vector<openarm::damiao_motor::MotorType> parse_motor_types(const std::string & value) const;
  long get_joint_id(const std::string & joint_name) const;
  void sync_command_from_state();
  void load_joint_position_limits();
  void clamp_command_by_motor_limits(std::vector<openarm::damiao_motor::MITParam> & params) const;
  void publish_mujoco_command() const;

  std::array<double, kArmJointCount> q_{};
  std::array<double, kArmJointCount> qd_{};
  std::array<double, kArmJointCount> tau_{};
  std::array<double, kArmJointCount> cmd_q_{};
  std::array<double, kArmJointCount> cmd_qd_{};
  std::array<double, kArmJointCount> cmd_tau_{};
  std::array<double, kArmJointCount> default_kp_{{180.0, 200.0, 200.0, 180.0, 180.0, 200.0}};
  std::array<double, kArmJointCount> default_kd_{{5.0, 5.0, 5.0, 5.0, 5.0, 5.0}};
  std::array<double, kArmJointCount> max_velocity_{{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}};
  std::array<double, kArmJointCount> min_position_{
    {-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}};
  std::array<double, kArmJointCount> max_position_{
    {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()}};
  std::array<double, kArmJointCount> current_kp_{{180.0, 200.0, 200.0, 180.0, 180.0, 200.0}};
  std::array<double, kArmJointCount> current_kd_{{5.0, 5.0, 5.0, 5.0, 5.0, 5.0}};

  std::string can_interface_{"can0"};
  bool can_fd_{false};
  int recv_timeout_us_{500};
  bool publish_mujoco_cmd_{true};
  std::string cmd_topic_{"mit_joint_commands"};

  std::vector<openarm::damiao_motor::MotorType> motor_types_;
  std::vector<uint32_t> send_can_ids_;
  std::vector<uint32_t> recv_can_ids_;
  std::size_t controlled_joint_count_{0};

  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  bool active_{false};

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<MITCmdArray>::SharedPtr cmd_pub_;
};

}  // namespace lightarm_ros2_control

#endif
