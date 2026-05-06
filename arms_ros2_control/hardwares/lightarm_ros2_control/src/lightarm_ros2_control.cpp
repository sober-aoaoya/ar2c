#include "lightarm_ros2_control/lightarm_ros2_control.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace lightarm_ros2_control
{

namespace
{

std::string to_lower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

std::pair<std::string, std::string> split_interface(const std::string & value)
{
  const auto sep = value.find('/');
  if (sep == std::string::npos) {
    return {value, ""};
  }
  return {value.substr(0, sep), value.substr(sep + 1)};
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

}  // namespace

hardware_interface::CallbackReturn LightarmHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_configure(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.empty()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  can_interface_ = param_or("can_interface", "can0");
  can_fd_ = bool_param_or("can_fd", false);
  recv_timeout_us_ = int_param_or("recv_timeout_us", 500);
  publish_mujoco_cmd_ = bool_param_or("publish_mujoco_cmd", true);
  cmd_topic_ = param_or("cmd_topic", "mit_joint_commands");

  motor_types_ = parse_motor_types(param_or(
      "motor_types",
      "DM4340,DM6248,DM4340,DM4340,DM4340,DM4340"));
  send_can_ids_ = parse_u32_list(param_or("send_can_ids", "1,2,3,4,5,6"));
  recv_can_ids_ = parse_u32_list(param_or("recv_can_ids", "17,18,19,20,21,22"));

  if (
    motor_types_.empty() || send_can_ids_.empty() || recv_can_ids_.empty() ||
    motor_types_.size() != send_can_ids_.size() || motor_types_.size() != recv_can_ids_.size())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  controlled_joint_count_ = std::min(info_.joints.size(), motor_types_.size());
  if (controlled_joint_count_ == 0) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  motor_types_.resize(controlled_joint_count_);
  send_can_ids_.resize(controlled_joint_count_);
  recv_can_ids_.resize(controlled_joint_count_);

  try {
    const auto default_kp_values = parse_double_list(param_or(
        "default_kp",
        "180.0,200.0,200.0,180.0,180.0,200.0"));
    const auto default_kd_values = parse_double_list(param_or(
        "default_kd",
        "5.0,5.0,5.0,5.0,5.0,5.0"));
    const auto max_velocity_values = parse_double_list(param_or(
        "max_velocity",
        "100.0,100.0,100.0,100.0,100.0,100.0"));
    if (
      default_kp_values.size() < controlled_joint_count_ ||
      default_kd_values.size() < controlled_joint_count_ ||
      max_velocity_values.size() < controlled_joint_count_)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    for (std::size_t i = 0; i < kArmJointCount; ++i) {
      if (i < default_kp_values.size()) {
        default_kp_[i] = default_kp_values[i];
      }
      if (i < default_kd_values.size()) {
        default_kd_[i] = default_kd_values[i];
      }
      if (i < max_velocity_values.size()) {
        if (max_velocity_values[i] <= 0.0) {
          return hardware_interface::CallbackReturn::ERROR;
        }
        max_velocity_[i] = max_velocity_values[i];
      }
      current_kp_[i] = default_kp_[i];
      current_kd_[i] = default_kd_[i];
    }
  } catch (const std::exception &) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  node_ = std::make_shared<rclcpp::Node>("lightarm_hardware_interface_bridge_node");
  load_joint_position_limits();

  arm_ = std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);
  arm_->init_arm_motors(motor_types_, send_can_ids_, recv_can_ids_);
  arm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

  if (publish_mujoco_cmd_) {
    cmd_pub_ = node_->create_publisher<MITCmdArray>(cmd_topic_, 10);
  }

  sync_command_from_state();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn LightarmHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_cleanup(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  cmd_pub_.reset();
  node_.reset();
  arm_.reset();
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn LightarmHardwareInterface::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_shutdown(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  cmd_pub_.reset();
  node_.reset();
  arm_.reset();
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn LightarmHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_activate(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!arm_) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  arm_->enable_all();
  arm_->recv_all(recv_timeout_us_);
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn LightarmHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_deactivate(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (arm_) {
    arm_->disable_all();
  }
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn LightarmHardwareInterface::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_error(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (arm_) {
    arm_->disable_all();
  }
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> LightarmHardwareInterface::export_state_interfaces()
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  std::vector<hardware_interface::StateInterface> state_interfaces;
  const std::size_t n = std::min<std::size_t>(kArmJointCount, info_.joints.size());
  state_interfaces.reserve(n * 3);

  for (std::size_t i = 0; i < n; ++i) {
    const auto & name = info_.joints[i].name;
    state_interfaces.emplace_back(name, HW_IF_POSITION, &q_[i]);
    state_interfaces.emplace_back(name, HW_IF_VELOCITY, &qd_[i]);
    state_interfaces.emplace_back(name, HW_IF_EFFORT, &tau_[i]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> LightarmHardwareInterface::export_command_interfaces()
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  std::vector<hardware_interface::CommandInterface> cmd_interfaces;
  const std::size_t n = std::min<std::size_t>(kArmJointCount, info_.joints.size());
  cmd_interfaces.reserve(n * 5);

  for (std::size_t i = 0; i < n; ++i) {
    const auto & name = info_.joints[i].name;
    cmd_interfaces.emplace_back(name, HW_IF_POSITION, &cmd_q_[i]);
    cmd_interfaces.emplace_back(name, HW_IF_VELOCITY, &cmd_qd_[i]);
    cmd_interfaces.emplace_back(name, HW_IF_EFFORT, &cmd_tau_[i]);
    cmd_interfaces.emplace_back(name, "kp", &current_kp_[i]);
    cmd_interfaces.emplace_back(name, "kd", &current_kd_[i]);
  }

  return cmd_interfaces;
}

hardware_interface::return_type LightarmHardwareInterface::read(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!arm_) {
    return hardware_interface::return_type::ERROR;
  }

  if (active_) {
    arm_->refresh_all();
    arm_->recv_all(recv_timeout_us_);
  }

  const auto motors = arm_->get_arm().get_motors();
  const std::size_t n = std::min(controlled_joint_count_, motors.size());
  for (std::size_t i = 0; i < n; ++i) {
    q_[i] = motors[i].get_position();
    qd_[i] = motors[i].get_velocity();
    tau_[i] = motors[i].get_torque();
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type LightarmHardwareInterface::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!arm_ || !active_) {
    return hardware_interface::return_type::OK;
  }

  std::vector<openarm::damiao_motor::MITParam> params;
  params.reserve(controlled_joint_count_);
  for (std::size_t i = 0; i < controlled_joint_count_; ++i) {
    params.push_back(openarm::damiao_motor::MITParam{
      current_kp_[i], current_kd_[i], cmd_q_[i], cmd_qd_[i], cmd_tau_[i]});
  }

  clamp_command_by_motor_limits(params);
  for (std::size_t i = 0; i < controlled_joint_count_ && i < params.size(); ++i) {
    cmd_q_[i] = params[i].q;
    cmd_qd_[i] = params[i].dq;
    cmd_tau_[i] = params[i].tau;
  }
  arm_->get_arm().mit_control_all(params);
  arm_->recv_all(recv_timeout_us_);
  publish_mujoco_command();

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type LightarmHardwareInterface::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> &)
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  for (const auto & interface : start_interfaces) {
    const auto [joint_name, type] = split_interface(interface);
    const auto idx = get_joint_id(joint_name);
    if (type == HW_IF_POSITION) {
      current_kp_[idx] = default_kp_[idx];
      current_kd_[idx] = default_kd_[idx];
    } else if (type == HW_IF_VELOCITY) {
      current_kp_[idx] = 0.0;
      current_kd_[idx] = default_kd_[idx];
    } else if (type == HW_IF_EFFORT) {
      current_kp_[idx] = 0.0;
      current_kd_[idx] = 0.0;
    }
  }

  sync_command_from_state();
  return hardware_interface::return_type::OK;
}

std::string LightarmHardwareInterface::param_or(
  const std::string & key,
  const std::string & fallback) const
{
  const auto it = info_.hardware_parameters.find(key);
  if (it == info_.hardware_parameters.end()) {
    return fallback;
  }
  return it->second;
}

bool LightarmHardwareInterface::bool_param_or(const std::string & key, bool fallback) const
{
  const auto raw = to_lower(param_or(key, fallback ? "true" : "false"));
  if (raw == "true" || raw == "1" || raw == "yes" || raw == "on") {
    return true;
  }
  if (raw == "false" || raw == "0" || raw == "no" || raw == "off") {
    return false;
  }
  return fallback;
}

int LightarmHardwareInterface::int_param_or(const std::string & key, int fallback) const
{
  try {
    return std::stoi(param_or(key, std::to_string(fallback)));
  } catch (const std::exception &) {
    return fallback;
  }
}

std::vector<std::string> LightarmHardwareInterface::split_csv(const std::string & value) const
{
  std::vector<std::string> out;
  std::string token;
  for (const char ch : value) {
    if (ch == ',') {
      auto t = trim(token);
      if (!t.empty()) {
        out.push_back(std::move(t));
      }
      token.clear();
    } else {
      token.push_back(ch);
    }
  }
  auto t = trim(token);
  if (!t.empty()) {
    out.push_back(std::move(t));
  }
  return out;
}

std::vector<uint32_t> LightarmHardwareInterface::parse_u32_list(const std::string & value) const
{
  const auto tokens = split_csv(value);
  std::vector<uint32_t> out;
  out.reserve(tokens.size());
  for (const auto & token : tokens) {
    const auto parsed = static_cast<uint32_t>(std::stoul(token, nullptr, 0));
    out.push_back(parsed);
  }
  return out;
}

std::vector<double> LightarmHardwareInterface::parse_double_list(const std::string & value) const
{
  const auto tokens = split_csv(value);
  std::vector<double> out;
  out.reserve(tokens.size());
  for (const auto & token : tokens) {
    out.push_back(std::stod(token));
  }
  return out;
}

std::vector<openarm::damiao_motor::MotorType> LightarmHardwareInterface::parse_motor_types(
  const std::string & value) const
{
  const auto tokens = split_csv(value);
  std::vector<openarm::damiao_motor::MotorType> out;
  out.reserve(tokens.size());
  for (const auto & token : tokens) {
    out.push_back(parse_motor_type_token(token));
  }
  return out;
}

long LightarmHardwareInterface::get_joint_id(const std::string & joint_name) const
{
  for (std::size_t i = 0; i < std::min<std::size_t>(kArmJointCount, info_.joints.size()); ++i) {
    if (info_.joints[i].name == joint_name) {
      return static_cast<long>(i);
    }
  }
  throw std::out_of_range("unknown joint: " + joint_name);
}

void LightarmHardwareInterface::sync_command_from_state()
{
  for (std::size_t i = 0; i < kArmJointCount; ++i) {
    cmd_q_[i] = q_[i];
    cmd_qd_[i] = qd_[i];
    cmd_tau_[i] = 0.0;
  }
}

void LightarmHardwareInterface::load_joint_position_limits()
{
  const std::size_t n = std::min<std::size_t>(controlled_joint_count_, info_.joints.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto & joint = info_.joints[i];
    auto it = std::find_if(
      joint.command_interfaces.begin(), joint.command_interfaces.end(),
      [](const hardware_interface::InterfaceInfo & interface_info) {
        return interface_info.name == hardware_interface::HW_IF_POSITION;
      });
    if (it == joint.command_interfaces.end()) {
      continue;
    }

    try {
      if (!it->min.empty()) {
        min_position_[i] = std::stod(it->min);
      }
      if (!it->max.empty()) {
        max_position_[i] = std::stod(it->max);
      }
    } catch (const std::exception & e) {
      if (node_) {
        RCLCPP_ERROR(
          node_->get_logger(),
          "Failed to parse position limits for joint %s: %s",
          joint.name.c_str(), e.what());
      }
      min_position_[i] = -std::numeric_limits<double>::infinity();
      max_position_[i] = std::numeric_limits<double>::infinity();
      continue;
    }

    if (node_ && std::isfinite(min_position_[i]) && std::isfinite(max_position_[i])) {
      RCLCPP_INFO(
        node_->get_logger(),
        "Loaded ros2_control position limits for %s: [%.6f, %.6f]",
        joint.name.c_str(), min_position_[i], max_position_[i]);
    }
  }
}

void LightarmHardwareInterface::clamp_command_by_motor_limits(
  std::vector<openarm::damiao_motor::MITParam> & params) const
{
  const std::size_t n = std::min<std::size_t>(params.size(), motor_types_.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto limit = openarm::damiao_motor::Motor::get_limit_param(motor_types_[i]);
    const auto dq_limit = std::min(limit.vMax, max_velocity_[i]);

    const double requested_q = params[i].q;
    const double ros2_min_q = std::isfinite(min_position_[i]) ? min_position_[i] : -limit.pMax;
    const double ros2_max_q = std::isfinite(max_position_[i]) ? max_position_[i] : limit.pMax;
    params[i].q = std::clamp(requested_q, ros2_min_q, ros2_max_q);
    params[i].q = std::clamp(params[i].q, -limit.pMax, limit.pMax);
    params[i].dq = std::clamp(params[i].dq, -dq_limit, dq_limit);
    params[i].tau = std::clamp(params[i].tau, -limit.tMax, limit.tMax);

    if (node_ && std::abs(params[i].q - requested_q) > 1e-9) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Joint %s position command clamped from %.6f to %.6f",
        info_.joints[i].name.c_str(), requested_q, params[i].q);
    }
  }
}

void LightarmHardwareInterface::publish_mujoco_command() const
{
  if (!publish_mujoco_cmd_ || !cmd_pub_) {
    return;
  }

  MITCmdArray msg;
  msg.stamp = node_->now();
  msg.commands.reserve(controlled_joint_count_);
  for (std::size_t i = 0; i < controlled_joint_count_; ++i) {
    MITCmd cmd;
    cmd.name = info_.joints[i].name;
    cmd.q = cmd_q_[i];
    cmd.dq = cmd_qd_[i];
    cmd.kp = current_kp_[i];
    cmd.kd = current_kd_[i];
    cmd.tau = cmd_tau_[i];
    msg.commands.push_back(cmd);
  }
  cmd_pub_->publish(msg);
}

}  // namespace lightarm_ros2_control

PLUGINLIB_EXPORT_CLASS(
  lightarm_ros2_control::LightarmHardwareInterface,
  hardware_interface::SystemInterface)
