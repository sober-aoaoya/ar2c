#include "mujoco_ros2_control/mujoco_ros2_control.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/qos.hpp"

namespace mujoco_ros2_control
{

hardware_interface::CallbackReturn MujocoSystemInterface::on_init(
  const hardware_interface::HardwareInfo & hardware_info)
{
  if (
    hardware_interface::SystemInterface::on_init(hardware_info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.empty()) {
    RCLCPP_ERROR(logger_, "No joints in hardware info, cannot initialize mujoco_ros2_control.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const std::size_t n = info_.joints.size();
  joint_index_map_.clear();
  for (std::size_t i = 0; i < n; ++i) {
    joint_index_map_[info_.joints[i].name] = i;
  }

  // NOTE: Exported interface handles point to these vectors.
  // Keep storage stable after on_init to avoid invalid pointers.
  state_pos_.resize(n, 0.0);
  state_vel_.resize(n, 0.0);
  state_eff_.resize(n, 0.0);
  cmd_pos_.resize(n, 0.0);
  cmd_vel_.resize(n, 0.0);
  cmd_eff_.resize(n, 0.0);
  cmd_kp_.resize(n, 0.0);
  cmd_kd_.resize(n, 0.0);
  default_kp_.resize(n, 120.0);
  default_kd_.resize(n, 10.0);
  torque_limit_.resize(n, 20.0);
  velocity_limit_.resize(n, 100.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_configure(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.empty()) {
    RCLCPP_ERROR(logger_, "No joints in hardware info, cannot configure mujoco_ros2_control.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const std::size_t n = info_.joints.size();
  if (
    state_pos_.size() != n || state_vel_.size() != n || state_eff_.size() != n ||
    cmd_pos_.size() != n || cmd_vel_.size() != n || cmd_eff_.size() != n ||
    cmd_kp_.size() != n || cmd_kd_.size() != n)
  {
    RCLCPP_ERROR(logger_, "Invalid buffer sizes detected in on_configure, aborting.");
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::fill(state_pos_.begin(), state_pos_.end(), 0.0);
  std::fill(state_vel_.begin(), state_vel_.end(), 0.0);
  std::fill(state_eff_.begin(), state_eff_.end(), 0.0);
  std::fill(cmd_pos_.begin(), cmd_pos_.end(), 0.0);
  std::fill(cmd_vel_.begin(), cmd_vel_.end(), 0.0);
  std::fill(cmd_eff_.begin(), cmd_eff_.end(), 0.0);

  default_kp_ = get_double_param_list("default_kp", std::vector<double>{120.0}, n);
  default_kd_ = get_double_param_list("default_kd", std::vector<double>{10.0}, n);
  for (std::size_t i = 0; i < n; ++i) {
    cmd_kp_[i] = default_kp_[i];
    cmd_kd_[i] = default_kd_[i];
  }
  torque_limit_ = get_double_param_list("max_torque", std::vector<double>{20.0}, n);
  velocity_limit_ = get_double_param_list("max_velocity", std::vector<double>{100.0}, n);

  use_internal_state_fallback_ = get_bool_param("internal_state_fallback", true);
  fallback_position_gain_ = std::max(0.0, get_double_param("internal_state_gain", 10.0));

  rt_state_.writeFromNonRT(DynState::SharedPtr());
  start_ros();
  RCLCPP_INFO(
    logger_,
    "Configured mujoco_ros2_control: joints=%zu, cmd_topic=%s, state_topic=%s",
    n, param_or("cmd_topic", "mit_joint_commands_sim").c_str(),
    param_or("state_topic", "arm_joint_states").c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_cleanup(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_cleanup(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  stop_ros();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_shutdown(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  stop_ros();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_activate(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_.store(true);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_deactivate(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_.store(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoSystemInterface::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  if (
    hardware_interface::SystemInterface::on_error(previous_state) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_.store(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MujocoSystemInterface::export_state_interfaces()
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(info_.joints.size() * 3);
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & name = info_.joints[i].name;
    interfaces.emplace_back(name, HW_IF_POSITION, &state_pos_[i]);
    interfaces.emplace_back(name, HW_IF_VELOCITY, &state_vel_[i]);
    interfaces.emplace_back(name, HW_IF_EFFORT, &state_eff_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> MujocoSystemInterface::export_command_interfaces()
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(info_.joints.size() * 5);
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & name = info_.joints[i].name;
    interfaces.emplace_back(name, HW_IF_POSITION, &cmd_pos_[i]);
    interfaces.emplace_back(name, HW_IF_VELOCITY, &cmd_vel_[i]);
    interfaces.emplace_back(name, HW_IF_EFFORT, &cmd_eff_[i]);
    interfaces.emplace_back(name, "kp", &cmd_kp_[i]);
    interfaces.emplace_back(name, "kd", &cmd_kd_[i]);
  }
  return interfaces;
}

hardware_interface::return_type MujocoSystemInterface::read(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  auto state_ptr = rt_state_.readFromRT();
  if (!state_ptr || !(*state_ptr)) {
    if (use_internal_state_fallback_) {
      apply_fallback_state_update(std::max(period.seconds(), 1e-4));
    }
    return hardware_interface::return_type::OK;
  }

  const auto & msg = **state_ptr;
  const std::size_t joint_count = std::min(msg.joint_names.size(), msg.interface_values.size());
  for (std::size_t i = 0; i < joint_count; ++i) {
    const auto it = joint_index_map_.find(msg.joint_names[i]);
    if (it == joint_index_map_.end()) {
      continue;
    }
    const std::size_t idx = it->second;
    const auto & interfaces = msg.interface_values[i];
    const std::size_t m = std::min(interfaces.interface_names.size(), interfaces.values.size());
    for (std::size_t k = 0; k < m; ++k) {
      const auto & iface = interfaces.interface_names[k];
      const double value = interfaces.values[k];
      if (iface == "position") {
        state_pos_[idx] = value;
      } else if (iface == "velocity") {
        state_vel_[idx] = value;
      } else if (iface == "effort") {
        state_eff_[idx] = value;
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystemInterface::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  saturate_commands();
  if (!active_.load() || !cmd_pub_) {
    return hardware_interface::return_type::OK;
  }

  MITCmdArray out;
  out.stamp = node_->get_clock()->now();
  out.commands.reserve(info_.joints.size());
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    MITCmd cmd;
    cmd.name = info_.joints[i].name;
    cmd.q = cmd_pos_[i];
    cmd.dq = cmd_vel_[i];
    cmd.kp = cmd_kp_[i];
    cmd.kd = cmd_kd_[i];
    cmd.tau = cmd_eff_[i];
    out.commands.emplace_back(std::move(cmd));
  }

  cmd_pub_->publish(out);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystemInterface::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> &)
{
  using hardware_interface::HW_IF_EFFORT;
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  for (const auto & interface : start_interfaces) {
    const auto [joint_name, type] = split_interface(interface);
    const auto it = joint_index_map_.find(joint_name);
    if (it == joint_index_map_.end()) {
      continue;
    }
    const std::size_t idx = it->second;
    if (type == HW_IF_POSITION) {
      cmd_kp_[idx] = default_kp_[idx];
      cmd_kd_[idx] = default_kd_[idx];
      cmd_pos_[idx] = state_pos_[idx];
      cmd_vel_[idx] = state_vel_[idx];
    } else if (type == HW_IF_VELOCITY) {
      cmd_kp_[idx] = 0.0;
      cmd_kd_[idx] = default_kd_[idx];
      cmd_vel_[idx] = state_vel_[idx];
    } else if (type == HW_IF_EFFORT) {
      cmd_kp_[idx] = 0.0;
      cmd_kd_[idx] = 0.0;
      cmd_eff_[idx] = 0.0;
    }
  }
  return hardware_interface::return_type::OK;
}

void MujocoSystemInterface::start_ros()
{
  if (ros_started_) {
    return;
  }

  const auto node_name = param_or("node_name", "mujoco_bridge_hardware_node");
  node_ = std::make_shared<rclcpp::Node>(node_name);

  rt_dyn_state_sub_ = node_->create_subscription<DynState>(
    param_or("state_topic", "arm_joint_states"),
    rclcpp::SensorDataQoS(),
    [this](const DynState::SharedPtr msg) { rt_state_.writeFromNonRT(msg); });

  rclcpp::QoS cmd_qos(rclcpp::KeepLast(10));
  cmd_qos.reliable();
  cmd_qos.durability_volatile();
  cmd_pub_ = node_->create_publisher<MITCmdArray>(param_or("cmd_topic", "mit_joint_commands_sim"), cmd_qos);

  exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  exec_->add_node(node_);

  spinning_.store(true);
  spin_thread_ = std::thread([this]() {
    while (spinning_.load()) {
      exec_->spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  ros_started_ = true;
}

void MujocoSystemInterface::stop_ros()
{
  if (!ros_started_) {
    return;
  }

  spinning_.store(false);
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }

  if (exec_ && node_) {
    exec_->remove_node(node_);
  }
  rt_dyn_state_sub_.reset();
  cmd_pub_.reset();
  exec_.reset();
  node_.reset();
  ros_started_ = false;
}

void MujocoSystemInterface::apply_fallback_state_update(double dt)
{
  const double alpha = std::clamp(fallback_position_gain_ * dt, 0.0, 1.0);
  for (std::size_t i = 0; i < state_pos_.size(); ++i) {
    const double prev_q = state_pos_[i];
    const double target_q = cmd_pos_[i];
    const double new_q = prev_q + alpha * (target_q - prev_q);
    state_pos_[i] = new_q;
    state_vel_[i] = (new_q - prev_q) / dt;
    state_eff_[i] = cmd_eff_[i];
  }
}

void MujocoSystemInterface::saturate_commands()
{
  for (std::size_t i = 0; i < cmd_eff_.size(); ++i) {
    cmd_eff_[i] = std::clamp(cmd_eff_[i], -torque_limit_[i], torque_limit_[i]);
    cmd_vel_[i] = std::clamp(cmd_vel_[i], -velocity_limit_[i], velocity_limit_[i]);
    cmd_kp_[i] = std::max(0.0, cmd_kp_[i]);
    cmd_kd_[i] = std::max(0.0, cmd_kd_[i]);
  }
}

std::string MujocoSystemInterface::param_or(const std::string & key, const std::string & fallback) const
{
  const auto it = info_.hardware_parameters.find(key);
  if (it == info_.hardware_parameters.end()) {
    return fallback;
  }
  return it->second;
}

std::vector<double> MujocoSystemInterface::parse_double_list(const std::string & raw) const
{
  std::vector<double> out;
  std::stringstream ss(raw);
  std::string token;
  while (std::getline(ss, token, ',')) {
    if (token.empty()) {
      continue;
    }
    out.push_back(std::stod(token));
  }
  return out;
}

std::vector<double> MujocoSystemInterface::get_double_param_list(
  const std::string & key,
  const std::vector<double> & fallback,
  std::size_t target_size) const
{
  std::vector<double> values = fallback;
  try {
    values = parse_double_list(param_or(key, ""));
  } catch (const std::exception &) {
    values = fallback;
  }

  if (values.empty()) {
    values = fallback;
  }
  if (values.empty()) {
    values = std::vector<double>{0.0};
  }

  if (values.size() < target_size) {
    values.resize(target_size, values.back());
  } else if (values.size() > target_size) {
    values.resize(target_size);
  }
  return values;
}

double MujocoSystemInterface::get_double_param(const std::string & key, double fallback) const
{
  try {
    return std::stod(param_or(key, std::to_string(fallback)));
  } catch (const std::exception &) {
    return fallback;
  }
}

bool MujocoSystemInterface::get_bool_param(const std::string & key, bool fallback) const
{
  const auto raw = to_lower(param_or(key, fallback ? "true" : "false"));
  return !(raw == "0" || raw == "false" || raw == "off" || raw == "no");
}

std::pair<std::string, std::string> MujocoSystemInterface::split_interface(const std::string & value)
{
  const auto sep = value.find('/');
  if (sep == std::string::npos) {
    return {value, ""};
  }
  return {value.substr(0, sep), value.substr(sep + 1)};
}

std::string MujocoSystemInterface::to_lower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

}  // namespace mujoco_ros2_control

PLUGINLIB_EXPORT_CLASS(
  mujoco_ros2_control::MujocoSystemInterface,
  hardware_interface::SystemInterface)
