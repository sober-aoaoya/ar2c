#pragma once

#include <memory>
#include <arms_controller_common/FSM/FSMState.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ocs2_wbc_controller
{

// Forward declaration – avoids circular include with CtrlComponent.h
class CtrlComponent;

/**
 * WBC state: runs the QP-based whole-body controller each cycle.
 *
 * Control output per cycle (padp-standard single-step integration):
 *   1. Read q, dq from hardware state interfaces.
 *   2. Ask CtrlComponent to run WBC: get x = [ddq, F_ee, tau].
 *   3. ONE-STEP integration from CURRENT measured state (NOT accumulated):
 *        dq_des = dq_meas + ddq * dt
 *        q_des  = q_meas  + dq_des * dt
 *   4. Send to hardware: {q_des, dq_des, kp_wbc, kd_wbc, tau_ff=tau}
 *
 * This matches padp's PADPLocoManipulationController: desired_qdot/q are
 * computed from getRBDState() (measured) each cycle, preventing windup.
 *
 * FSM transitions out:
 *   cmd 100 → HOME
 *   cmd 101 → HOLD
 *   cmd 102 → WORK
 *   cmd 104 → EE Force ON  (handled internally, no state change)
 *   cmd 105 → EE Force OFF (handled internally, no state change)
 */
class StateWBC : public arms_controller_common::FSMState
{
public:
    StateWBC(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
             std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
             std::shared_ptr<CtrlComponent> ctrl_component);

    void enter() override;
    void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    void exit() override;
    arms_controller_common::FSMStateName checkChange() override;

    void setWbcGains(double kp, double kd)
    {
        kp_wbc_ = kp;
        kd_wbc_ = kd;
    }

private:
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
    std::shared_ptr<CtrlComponent> ctrl_component_;

    // One-step integrated desired state (recomputed from q_meas each cycle)
    std::vector<double> q_des_;
    std::vector<double> dq_des_;

    // Small PD gains sent to hardware (in addition to tau feedforward)
    double kp_wbc_{0.0};
    double kd_wbc_{0.0};

    // Cached from param wbc.debug.trace_joint_index (read once on first run)
    int trace_joint_index_{-2};
};

} // namespace ocs2_wbc_controller
