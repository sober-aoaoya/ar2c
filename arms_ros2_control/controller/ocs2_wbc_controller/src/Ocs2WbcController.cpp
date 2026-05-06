#include "ocs2_wbc_controller/Ocs2WbcController.h"

#include <algorithm>
#include <rclcpp/rclcpp.hpp>

namespace ocs2_wbc_controller
{
namespace
{
/** Match Loaned*Interface::get_prefix_name() to controller joint_names_ index (supports command_prefix). */
std::size_t jointIndexFromPrefix(
    const std::vector<std::string>& joint_names,
    const std::string& command_prefix,
    const std::string& prefix_name)
{
    for (std::size_t i = 0; i < joint_names.size(); ++i)
    {
        const std::string expected =
            command_prefix.empty()
                ? joint_names[i]
                : command_prefix + "/" + joint_names[i];
        if (prefix_name == expected)
        {
            return i;
        }
    }
    return joint_names.size();
}

void sortCmdByJointOrder(
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>& vec,
    const std::vector<std::string>& joint_names,
    const std::string& command_prefix)
{
    std::stable_sort(
        vec.begin(), vec.end(),
        [&](const std::reference_wrapper<hardware_interface::LoanedCommandInterface>& a,
            const std::reference_wrapper<hardware_interface::LoanedCommandInterface>& b)
        {
            const std::size_t ia = jointIndexFromPrefix(
                joint_names, command_prefix, a.get().get_prefix_name());
            const std::size_t ib = jointIndexFromPrefix(
                joint_names, command_prefix, b.get().get_prefix_name());
            return ia < ib;
        });
}

void sortStateByJointOrder(
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>& vec,
    const std::vector<std::string>& joint_names,
    const std::string& command_prefix)
{
    std::stable_sort(
        vec.begin(), vec.end(),
        [&](const std::reference_wrapper<hardware_interface::LoanedStateInterface>& a,
            const std::reference_wrapper<hardware_interface::LoanedStateInterface>& b)
        {
            const std::size_t ia = jointIndexFromPrefix(
                joint_names, command_prefix, a.get().get_prefix_name());
            const std::size_t ib = jointIndexFromPrefix(
                joint_names, command_prefix, b.get().get_prefix_name());
            return ia < ib;
        });
}
} // namespace

// ---------------------------------------------------------------------------
// on_init
// ---------------------------------------------------------------------------
controller_interface::CallbackReturn Ocs2WbcController::on_init()
{
    try
    {
        get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);

        command_prefix_          = auto_declare<std::string>("command_prefix", "");
        joint_names_             = auto_declare<std::vector<std::string>>("joints", {});
        command_interface_types_ = auto_declare<std::vector<std::string>>(
            "command_interfaces", {"position", "velocity", "effort", "kp", "kd"});
        state_interface_types_   = auto_declare<std::vector<std::string>>(
            "state_interfaces", {"position", "velocity", "effort"});

        home_pos_   = auto_declare<std::vector<double>>("home_pos", {});
        work_pos_   = auto_declare<std::vector<double>>("work_pos", {});
        base_frame_ = auto_declare<std::string>("base_frame", "world");
        ee_frame_   = auto_declare<std::string>("ee_frame",   "link06");

        // WBC parameters (pre-declare so on_configure can read them)
        auto_declare<bool>("wbc.enable_dynamics_projection", true);
        auto_declare<bool>("wbc.enable_force_task",          false);
        auto_declare<bool>("wbc.use_wrench_feedback",        false);

        auto_declare<std::string>("wbc.topic.ee_pose_cmd",    "/wbc/ee_pose_cmd");
        auto_declare<std::string>("wbc.topic.ee_twist_cmd",   "/wbc/ee_twist_cmd");
        auto_declare<std::string>("wbc.topic.ee_wrench_cmd",  "/wbc/ee_wrench_cmd");
        auto_declare<std::string>("wbc.topic.ee_wrench_state","/wbc/ee_wrench_state");
        auto_declare<std::string>("wbc.topic.ee_target_pose", "/wbc/ee_target_pose");

        auto_declare<bool>("wbc.target.zero_twist_on_pose_cmd", true);
        auto_declare<bool>("wbc.target.enable_internal_twist_integration", true);
        auto_declare<double>("wbc.target.twist_cmd_timeout", 0.2);
        auto_declare<double>("wbc.target.ee_position_distance_constraint", 0.0);
        auto_declare<double>("wbc.target.approach_lin_speed", 0.15);  // m/s
        auto_declare<double>("wbc.target.approach_ang_speed", 0.8);   // rad/s

        auto_declare<int>   ("wbc.qp.max_iteration",           100);
        auto_declare<double>("wbc.qp.hessian_regularization",  1e-6);
        auto_declare<double>("wbc.qp.constraint_tolerance",    1e-6);

        auto_declare<double>("wbc.gain.joint_pd_kp",  200.0);
        auto_declare<double>("wbc.gain.joint_pd_kd",   10.0);
        auto_declare<std::vector<double>>("wbc.gain.joint_pd_kp_per_joint", {});
        auto_declare<std::vector<double>>("wbc.gain.joint_pd_kd_per_joint", {});
        auto_declare<double>("wbc.gain.ee_pos_kp",     10.0);
        auto_declare<double>("wbc.gain.ee_pos_kd",      4.0);
        auto_declare<double>("wbc.gain.ee_ori_kp",      2.0);
        auto_declare<double>("wbc.gain.ee_ori_kd",      1.0);
        auto_declare<double>("wbc.gain.ee_force_kp",    0.2);
        auto_declare<double>("wbc.gain.ee_torque_kp",   0.1);

        auto_declare<double>("wbc.weight.ee_pose",    10.0);  // position (linear)
        auto_declare<double>("wbc.weight.ee_ori",      2.0);  // orientation (angular)
        auto_declare<double>("wbc.weight.ee_twist",    2.0);
        auto_declare<double>("wbc.weight.ee_wrench",   1.0);
        auto_declare<double>("wbc.weight.joint_pd",    2.0);
        auto_declare<double>("wbc.weight.prior",       1.0);
        auto_declare<double>("wbc.weight.ddq_reg",  5e-3);
        auto_declare<double>("wbc.weight.tau_reg",  5e-4);
        auto_declare<double>("wbc.weight.fc_reg",   2e-3);

        auto_declare<double>("wbc.limit.ddq",    20.0);
        auto_declare<double>("wbc.limit.tau",    60.0);
        auto_declare<double>("wbc.limit.force",  50.0);
        auto_declare<double>("wbc.limit.torque",  2.0);

        auto_declare<long>("switch_command_base", 100);
        kp_wbc_ = auto_declare<double>("default_kp_wbc", 0.0);
        kd_wbc_ = auto_declare<double>("default_kd_wbc", 0.0);

        // Set >= 0 to log that joint index (controller order = joints list) at 2 Hz in StateWBC
        auto_declare<int>("wbc.debug.trace_joint_index", -1);

        // PD gains used by StateHome / StateHold / StateWork in MIX control mode
        ctrl_interfaces_.default_gains_ = auto_declare<std::vector<double>>("default_gains", {20.0, 2.0});

        // FSM base-class parameters (StateHome / StateHold / StateMoveJ read these at runtime)
        auto_declare<double>("home_duration",             3.0);
        auto_declare<double>("home_tanh_scale",           3.0);
        auto_declare<std::string>("home_interpolation_type", "tanh");
        auto_declare<double>("hold_position_threshold",   0.1);
        auto_declare<double>("movej_duration",            2.0);
        auto_declare<double>("movej_tanh_scale",          3.0);
        auto_declare<std::string>("movej_interpolation_type", "tanh");
        auto_declare<double>("movej_trajectory_duration", 0.5);
        auto_declare<double>("movej_trajectory_blend_ratio", 0.0);

        // Build CtrlComponent
        ctrl_component_ = std::make_shared<CtrlComponent>(get_node());
        ctrl_component_->loadParams();

        // Build FSM states
        state_list_.home = std::make_shared<StateHome>(ctrl_interfaces_, get_node());
        if (home_pos_.empty() && !joint_names_.empty())
            home_pos_.assign(joint_names_.size(), 0.0);
        state_list_.home->setHomePosition(home_pos_);

        state_list_.hold = std::make_shared<StateHold>(ctrl_interfaces_, get_node());

        state_list_.work = std::make_shared<StateWork>(
            ctrl_interfaces_, get_node(), joint_names_);
        if (work_pos_.empty() && !home_pos_.empty())
            work_pos_ = home_pos_;
        state_list_.work->setWorkPosition(work_pos_);

        state_list_.wbc = std::make_shared<StateWBC>(
            ctrl_interfaces_, get_node(), ctrl_component_);
        state_list_.wbc->setWbcGains(kp_wbc_, kd_wbc_);

        return controller_interface::CallbackReturn::SUCCESS;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "[Ocs2WbcController] on_init exception: %s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }
}

// ---------------------------------------------------------------------------
// on_configure
// ---------------------------------------------------------------------------
controller_interface::CallbackReturn Ocs2WbcController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
    // FSM command subscription
    fsm_command_sub_ = get_node()->create_subscription<std_msgs::msg::Int32>(
        "/fsm_command", 10,
        [this](const std_msgs::msg::Int32::SharedPtr msg)
        {
            ctrl_interfaces_.fsm_command_ = msg->data;
        });

    // Subscribe to /robot_description (transient_local) → init Pinocchio
    robot_description_sub_ = get_node()->create_subscription<std_msgs::msg::String>(
        "/robot_description",
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg)
        {
            ctrl_component_->initializeFromRobotDescription(
                msg->data, base_frame_, ee_frame_, joint_names_);
        });

    // Setup EE command subscriptions
    ctrl_component_->setupSubscriptions();

    // Setup StateMoveJ subscriptions for WORK state
    state_list_.work->setupSubscriptions("target_joint_position", false);
    state_list_.work->setupTrajectorySubscription();

    return controller_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// Interface configuration
// ---------------------------------------------------------------------------
controller_interface::InterfaceConfiguration
Ocs2WbcController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration conf{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    conf.names.reserve(joint_names_.size() * command_interface_types_.size());
    for (const auto& jname : joint_names_)
    {
        for (const auto& itype : command_interface_types_)
        {
            const std::string jn = command_prefix_.empty() ? jname
                                   : command_prefix_ + "/" + jname;
            conf.names.push_back(jn + "/" + itype);
        }
    }
    return conf;
}

controller_interface::InterfaceConfiguration
Ocs2WbcController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration conf{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    conf.names.reserve(joint_names_.size() * state_interface_types_.size());
    for (const auto& jname : joint_names_)
    {
        for (const auto& itype : state_interface_types_)
        {
            conf.names.push_back(jname + "/" + itype);
        }
    }
    return conf;
}

// ---------------------------------------------------------------------------
// on_activate
// ---------------------------------------------------------------------------
controller_interface::CallbackReturn Ocs2WbcController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
    ctrl_interfaces_.clear();

    for (auto& iface : command_interfaces_)
    {
        std::string itype = iface.get_interface_name();
        if (const size_t p = itype.find('/'); p != std::string::npos)
            itype = itype.substr(p + 1);
        auto it = command_interface_map_.find(itype);
        if (it != command_interface_map_.end())
            it->second->push_back(iface);
    }
    for (auto& iface : state_interfaces_)
    {
        auto it = state_interface_map_.find(iface.get_interface_name());
        if (it != state_interface_map_.end())
            it->second->push_back(iface);
    }

    // Enforce joint order from `joints` YAML — do not rely on CM iteration order.
    sortCmdByJointOrder(
        ctrl_interfaces_.joint_position_command_interface_, joint_names_, command_prefix_);
    sortCmdByJointOrder(
        ctrl_interfaces_.joint_velocity_command_interface_, joint_names_, command_prefix_);
    sortCmdByJointOrder(
        ctrl_interfaces_.joint_force_command_interface_, joint_names_, command_prefix_);
    sortCmdByJointOrder(
        ctrl_interfaces_.joint_kp_command_interface_, joint_names_, command_prefix_);
    sortCmdByJointOrder(
        ctrl_interfaces_.joint_kd_command_interface_, joint_names_, command_prefix_);
    sortStateByJointOrder(
        ctrl_interfaces_.joint_position_state_interface_, joint_names_, command_prefix_);
    sortStateByJointOrder(
        ctrl_interfaces_.joint_velocity_state_interface_, joint_names_, command_prefix_);
    sortStateByJointOrder(
        ctrl_interfaces_.joint_force_state_interface_, joint_names_, command_prefix_);

    ctrl_interfaces_.detectAndSetControlMode();
    ctrl_interfaces_.initializeLastSentPositions();

    // Start in HOLD state
    current_state_ = state_list_.hold;
    next_state_    = current_state_;
    next_state_name_ = current_state_->state_name;
    current_state_->enter();
    mode_ = FSMMode::NORMAL;

    return controller_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// on_deactivate
// ---------------------------------------------------------------------------
controller_interface::CallbackReturn Ocs2WbcController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/)
{
    release_interfaces();
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Ocs2WbcController::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/)
{ return controller_interface::CallbackReturn::SUCCESS; }

controller_interface::CallbackReturn Ocs2WbcController::on_error(
    const rclcpp_lifecycle::State& /*previous_state*/)
{ return controller_interface::CallbackReturn::SUCCESS; }

controller_interface::CallbackReturn Ocs2WbcController::on_shutdown(
    const rclcpp_lifecycle::State& /*previous_state*/)
{ return controller_interface::CallbackReturn::SUCCESS; }

// ---------------------------------------------------------------------------
// update
// ---------------------------------------------------------------------------
controller_interface::return_type
Ocs2WbcController::update(const rclcpp::Time& time, const rclcpp::Duration& period)
{
    if (mode_ == FSMMode::NORMAL)
    {
        current_state_->run(time, period);
        next_state_name_ = current_state_->checkChange();
        if (next_state_name_ != current_state_->state_name)
        {
            mode_       = FSMMode::CHANGE;
            next_state_ = getNextState(next_state_name_);
            RCLCPP_INFO(get_node()->get_logger(),
                        "[Ocs2WbcController] FSM: %s → %s",
                        current_state_->state_name_string.c_str(),
                        next_state_ ? next_state_->state_name_string.c_str() : "INVALID");
        }
    }
    else if (mode_ == FSMMode::CHANGE)
    {
        current_state_->exit();
        current_state_ = next_state_;
        if (current_state_)
            current_state_->enter();
        mode_ = FSMMode::NORMAL;
        ctrl_interfaces_.fsm_command_ = 0;
    }
    return controller_interface::return_type::OK;
}

// ---------------------------------------------------------------------------
// getNextState
// ---------------------------------------------------------------------------
std::shared_ptr<FSMState> Ocs2WbcController::getNextState(FSMStateName name) const
{
    switch (name)
    {
    case FSMStateName::HOME:  return state_list_.home;
    case FSMStateName::HOLD:  return state_list_.hold;
    case FSMStateName::WORK:  return state_list_.work;
    case FSMStateName::OCS2:  return state_list_.wbc;   // WBC state
    default:
        return state_list_.invalid;
    }
}

} // namespace ocs2_wbc_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    ocs2_wbc_controller::Ocs2WbcController,
    controller_interface::ControllerInterface)
