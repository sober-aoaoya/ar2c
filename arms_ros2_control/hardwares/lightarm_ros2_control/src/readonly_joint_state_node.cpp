#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "openarm/can/socket/openarm.hpp"
#include "openarm/damiao_motor/dm_motor_constants.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace
{

std::string to_lower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

std::string trim(std::string value)
{
  const auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), [&](unsigned char c) {
    return !is_space(c);
  }));
  value.erase(std::find_if(value.rbegin(), value.rend(), [&](unsigned char c) {
    return !is_space(c);
  }).base(), value.end());
  return value;
}

std::vector<std::string> split_csv(const std::string & value)
{
  std::vector<std::string> tokens;
  std::string current;
  for (char c : value) {
    if (c == ',') {
      const auto token = trim(current);
      if (!token.empty()) {
        tokens.push_back(token);
      }
      current.clear();
      continue;
    }
    current.push_back(c);
  }
  const auto tail = trim(current);
  if (!tail.empty()) {
    tokens.push_back(tail);
  }
  return tokens;
}

openarm::damiao_motor::MotorType parse_motor_type_token(const std::string & token)
{
  using openarm::damiao_motor::MotorType;
  const auto key = to_lower(token);
  if (key == "dm3507") {return MotorType::DM3507;}
  if (key == "dm4310") {return MotorType::DM4310;}
  if (key == "dm4310_48v") {return MotorType::DM4310_48V;}
  if (key == "dm4340") {return MotorType::DM4340;}
  if (key == "dm4340_48v") {return MotorType::DM4340_48V;}
  if (key == "dm6006") {return MotorType::DM6006;}
  if (key == "dm8006") {return MotorType::DM8006;}
  if (key == "dm8009") {return MotorType::DM8009;}
  if (key == "dm10010l") {return MotorType::DM10010L;}
  if (key == "dm10010") {return MotorType::DM10010;}
  if (key == "dmh3510") {return MotorType::DMH3510;}
  if (key == "dmh6215") {return MotorType::DMH6215;}
  if (key == "dmg6220") {return MotorType::DMG6220;}
  if (key == "dm6248") {return MotorType::DM6248;}
  throw std::invalid_argument("unknown motor type: " + token);
}

std::vector<openarm::damiao_motor::MotorType> parse_motor_types(const std::string & value)
{
  const auto tokens = split_csv(value);
  std::vector<openarm::damiao_motor::MotorType> result;
  result.reserve(tokens.size());
  for (const auto & token : tokens) {
    result.push_back(parse_motor_type_token(token));
  }
  return result;
}

std::vector<uint32_t> parse_u32_list(const std::string & value)
{
  const auto tokens = split_csv(value);
  std::vector<uint32_t> result;
  result.reserve(tokens.size());
  for (const auto & token : tokens) {
    const auto raw = std::stoul(token, nullptr, 0);
    result.push_back(static_cast<uint32_t>(raw));
  }
  return result;
}

class ReadonlyJointStateNode : public rclcpp::Node
{
public:
  ReadonlyJointStateNode()
  : rclcpp::Node("lightarm_readonly_joint_state_node")
  {
    can_interface_ = declare_parameter<std::string>("can_interface", "can0");
    can_fd_ = declare_parameter<bool>("can_fd", false);
    recv_timeout_us_ = declare_parameter<int>("recv_timeout_us", 500);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 100.0);
    motor_types_ = parse_motor_types(declare_parameter<std::string>(
        "motor_types",
        "DM4340,DM6248,DM4340,DM4340,DM4340,DM4340"));
    send_can_ids_ = parse_u32_list(declare_parameter<std::string>(
        "send_can_ids",
        "0x01,0x02,0x03,0x04,0x05,0x06"));
    recv_can_ids_ = parse_u32_list(declare_parameter<std::string>(
        "recv_can_ids",
        "0x11,0x12,0x13,0x14,0x15,0x16"));
    joint_names_ = split_csv(declare_parameter<std::string>(
        "joint_names",
        "joint1,joint2,joint3,joint4,joint5,joint6"));

    if (
      motor_types_.empty() ||
      motor_types_.size() != send_can_ids_.size() ||
      motor_types_.size() != recv_can_ids_.size() ||
      motor_types_.size() != joint_names_.size())
    {
      throw std::runtime_error("motor_types/send_can_ids/recv_can_ids/joint_names size mismatch");
    }

    arm_ = std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);
    arm_->init_arm_motors(motor_types_, send_can_ids_, recv_can_ids_);
    arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
    arm_->disable_all();

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&ReadonlyJointStateNode::on_timer, this));
  }

private:
  void on_timer()
  {
    arm_->refresh_all();
    arm_->recv_all(recv_timeout_us_);

    const auto motors = arm_->get_arm().get_motors();
    const std::size_t n = std::min(joint_names_.size(), motors.size());

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name.reserve(n);
    msg.position.reserve(n);
    msg.velocity.reserve(n);
    msg.effort.reserve(n);

    for (std::size_t i = 0; i < n; ++i) {
      msg.name.push_back(joint_names_[i]);
      msg.position.push_back(motors[i].get_position());
      msg.velocity.push_back(motors[i].get_velocity());
      msg.effort.push_back(motors[i].get_torque());
    }
    joint_state_pub_->publish(msg);
  }

  std::string can_interface_;
  bool can_fd_{false};
  int recv_timeout_us_{500};
  double publish_rate_hz_{100.0};
  std::vector<openarm::damiao_motor::MotorType> motor_types_;
  std::vector<uint32_t> send_can_ids_;
  std::vector<uint32_t> recv_can_ids_;
  std::vector<std::string> joint_names_;
  std::unique_ptr<openarm::can::socket::OpenArm> arm_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadonlyJointStateNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
