#include <string>
#include <utility>
#include <vector>

#include "arms_ros2_control_msgs/msg/joint_waypoint.hpp"
#include "mit_motor_msgs/msg/mit_joint_command.hpp"
#include "mit_motor_msgs/msg/mit_joint_command_array.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mujoco_ros2_control
{
class NativeToMitAdapterNode final : public rclcpp::Node
{
public:
  NativeToMitAdapterNode() : Node("mujoco_ros2_control_native_to_mit_adapter")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "native_joint_waypoint");
    const auto output_topic = declare_parameter<std::string>("output_topic", "mit_joint_commands_sim");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    default_kp_ = declare_parameter<std::vector<double>>(
      "default_kp", std::vector<double>(joint_names_.size(), 80.0));
    default_kd_ = declare_parameter<std::vector<double>>(
      "default_kd", std::vector<double>(joint_names_.size(), 10.0));
    default_tau_ = declare_parameter<std::vector<double>>(
      "default_tau", std::vector<double>(joint_names_.size(), 0.0));
    use_velocity_field_ = declare_parameter<bool>("use_velocity_field", true);
    fill_missing_with_last_command_ = declare_parameter<bool>("fill_missing_with_last_command", true);

    normalize(default_kp_, 80.0);
    normalize(default_kd_, 10.0);
    normalize(default_tau_, 0.0);
    last_q_.assign(joint_names_.size(), 0.0);
    last_dq_.assign(joint_names_.size(), 0.0);

    publisher_ = create_publisher<mit_motor_msgs::msg::MITJointCommandArray>(output_topic, rclcpp::QoS(10));
    subscription_ = create_subscription<arms_ros2_control_msgs::msg::JointWaypoint>(
      input_topic, rclcpp::QoS(10),
      std::bind(&NativeToMitAdapterNode::onWaypoint, this, std::placeholders::_1));
  }

private:
  void normalize(std::vector<double> & values, double fallback)
  {
    if (values.empty()) {
      values.assign(joint_names_.size(), fallback);
      return;
    }
    if (values.size() < joint_names_.size()) {
      values.resize(joint_names_.size(), values.back());
      return;
    }
    if (values.size() > joint_names_.size()) {
      values.resize(joint_names_.size());
    }
  }

  double resolve(
    const std::vector<double> & input,
    const std::vector<double> & last,
    std::size_t i,
    double fallback) const
  {
    if (i < input.size()) {
      return input[i];
    }
    if (fill_missing_with_last_command_ && initialized_last_ && i < last.size()) {
      return last[i];
    }
    return fallback;
  }

  void onWaypoint(const arms_ros2_control_msgs::msg::JointWaypoint::SharedPtr msg)
  {
    mit_motor_msgs::msg::MITJointCommandArray out;
    out.stamp = now();
    out.commands.reserve(joint_names_.size());
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      mit_motor_msgs::msg::MITJointCommand cmd;
      cmd.name = joint_names_[i];
      cmd.q = resolve(msg->position, last_q_, i, 0.0);
      cmd.dq = use_velocity_field_ ? resolve(msg->velocity, last_dq_, i, 0.0) : 0.0;
      cmd.kp = default_kp_[i];
      cmd.kd = default_kd_[i];
      cmd.tau = default_tau_[i];
      out.commands.emplace_back(std::move(cmd));
    }
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      last_q_[i] = out.commands[i].q;
      last_dq_[i] = out.commands[i].dq;
    }
    initialized_last_ = true;
    publisher_->publish(std::move(out));
  }

  rclcpp::Publisher<mit_motor_msgs::msg::MITJointCommandArray>::SharedPtr publisher_;
  rclcpp::Subscription<arms_ros2_control_msgs::msg::JointWaypoint>::SharedPtr subscription_;
  std::vector<std::string> joint_names_;
  std::vector<double> default_kp_;
  std::vector<double> default_kd_;
  std::vector<double> default_tau_;
  std::vector<double> last_q_;
  std::vector<double> last_dq_;
  bool use_velocity_field_{true};
  bool fill_missing_with_last_command_{true};
  bool initialized_last_{false};
};
}  // namespace mujoco_ros2_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mujoco_ros2_control::NativeToMitAdapterNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
