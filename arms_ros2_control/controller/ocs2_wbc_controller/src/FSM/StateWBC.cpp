#include "ocs2_wbc_controller/FSM/StateWBC.h"
#include "ocs2_wbc_controller/control/CtrlComponent.h"

namespace ocs2_wbc_controller
{

StateWBC::StateWBC(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                   std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
                   std::shared_ptr<CtrlComponent> ctrl_component)
    : FSMState(arms_controller_common::FSMStateName::OCS2, "WBC", ctrl_interfaces)
    , node_(std::move(node))
    , ctrl_component_(std::move(ctrl_component))
{}

void StateWBC::enter()
{
    if (!ctrl_component_ || !ctrl_component_->ready()) return;

    const size_t n = ctrl_interfaces_.joint_position_state_interface_.size();
    q_des_.resize(n);
    dq_des_.resize(n, 0.0);

    // Seed q_des / dq_des from the current measured state
    for (size_t i = 0; i < n; ++i)
    {
        q_des_[i]  = ctrl_interfaces_.joint_position_state_interface_[i].get().get_value();
        dq_des_[i] = (ctrl_interfaces_.joint_velocity_state_interface_.size() > i)
                         ? ctrl_interfaces_.joint_velocity_state_interface_[i].get().get_value()
                         : 0.0;
    }

    // Lock EE target to the current EE pose so the arm holds still on entry
    ctrl_component_->resetTargetToCurrent(q_des_);

    RCLCPP_INFO(node_->get_logger(), "[StateWBC] Entered WBC state.");
}

void StateWBC::run(const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
    if (!ctrl_component_ || !ctrl_component_->ready()) return;

    if (trace_joint_index_ == -2)
    {
        trace_joint_index_ = node_->get_parameter("wbc.debug.trace_joint_index").as_int();
    }

    const double dt = period.seconds();
    const size_t n  = ctrl_interfaces_.joint_position_state_interface_.size();

    std::vector<double> q(n), dq(n);
    for (size_t i = 0; i < n; ++i)
    {
        q[i]  = ctrl_interfaces_.joint_position_state_interface_[i].get().get_value();
        dq[i] = ctrl_interfaces_.joint_velocity_state_interface_.size() > i
                    ? ctrl_interfaces_.joint_velocity_state_interface_[i].get().get_value()
                    : 0.0;
    }

    std::vector<double> ddq_out, tau_out;
    const bool ok = ctrl_component_->runWbc(q, dq, dt, ddq_out, tau_out);
    if (!ok)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[StateWBC] WBC QP failed, holding previous command.");
    }

    // Single-step integration from CURRENT measured state (padp standard).
    // Each cycle we restart from q_meas / dq_meas, so q_des can never diverge
    // even when the arm is torque-saturated and cannot follow the desired state.
    // This matches PADPLocoManipulationController lines 128-129:
    //   desired_qdot = getRBDState().tail(...) + qddot * dt   (from measured)
    //   desired_q    = getRBDState().segment(...) + desired_qdot * dt
    q_des_.resize(n);
    dq_des_.resize(n, 0.0);
    for (size_t i = 0; i < n && i < ddq_out.size(); ++i)
    {
        dq_des_[i] = dq[i] + ddq_out[i] * dt;  // ONE step from measured dq
        q_des_[i]  = q[i]  + dq_des_[i]  * dt; // ONE step from measured q
    }

    if (trace_joint_index_ >= 0 && static_cast<size_t>(trace_joint_index_) < n &&
        static_cast<size_t>(trace_joint_index_) < ddq_out.size() &&
        static_cast<size_t>(trace_joint_index_) < tau_out.size())
    {
        const size_t j = static_cast<size_t>(trace_joint_index_);
        RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 500,
            "[StateWBC] trace joint[%zu] (joints YAML order): q_meas=%.5f dq_meas=%.5f | "
            "ddq=%.3f -> q_des=%.5f dq_des=%.5f | tau_cmd=%.3f | kp=%.1f kd=%.1f",
            j, q[j], dq[j], ddq_out[j], q_des_[j], dq_des_[j], tau_out[j], kp_wbc_, kd_wbc_);
    }

    // Feed the one-step-ahead desired state to CtrlComponent's joint-PD task
    ctrl_component_->updateJointDesired(q_des_, dq_des_);

    // Send commands to hardware interfaces
    const size_t nc_pos = ctrl_interfaces_.joint_position_command_interface_.size();
    const size_t nc_vel = ctrl_interfaces_.joint_velocity_command_interface_.size();
    const size_t nc_eff = ctrl_interfaces_.joint_force_command_interface_.size();
    const size_t nc_kp  = ctrl_interfaces_.joint_kp_command_interface_.size();
    const size_t nc_kd  = ctrl_interfaces_.joint_kd_command_interface_.size();

    for (size_t i = 0; i < n; ++i)
    {
        if (i < nc_pos) ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(q_des_[i]);
        if (i < nc_vel) ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(dq_des_[i]);
        if (i < nc_eff && i < tau_out.size())
            ctrl_interfaces_.joint_force_command_interface_[i].get().set_value(tau_out[i]);
        if (i < nc_kp) ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(kp_wbc_);
        if (i < nc_kd) ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(kd_wbc_);
    }
}

void StateWBC::exit()
{
    RCLCPP_INFO(node_->get_logger(), "[StateWBC] Exiting WBC state.");
}

arms_controller_common::FSMStateName StateWBC::checkChange()
{
    const int32_t cmd = ctrl_interfaces_.fsm_command_;

    if (cmd == 100) return arms_controller_common::FSMStateName::HOME;
    if (cmd == 101) return arms_controller_common::FSMStateName::HOLD;
    if (cmd == 102) return arms_controller_common::FSMStateName::WORK;

    // Toggle force task internally (no state change)
    if (cmd == 104 && ctrl_component_)
    {
        ctrl_component_->enableForceTask(true);
        ctrl_interfaces_.fsm_command_ = 0;
        RCLCPP_INFO(node_->get_logger(), "[StateWBC] EE force task ENABLED.");
    }
    if (cmd == 105 && ctrl_component_)
    {
        ctrl_component_->enableForceTask(false);
        ctrl_interfaces_.fsm_command_ = 0;
        RCLCPP_INFO(node_->get_logger(), "[StateWBC] EE force task DISABLED.");
    }

    return arms_controller_common::FSMStateName::OCS2;  // stay in WBC
}

} // namespace ocs2_wbc_controller
