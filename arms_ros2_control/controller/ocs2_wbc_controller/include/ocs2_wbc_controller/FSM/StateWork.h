#pragma once

#include <vector>
#include <arms_controller_common/FSM/StateMoveJ.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ocs2_wbc_controller
{

/**
 * WORK state: interpolates arm joints to a predefined "work" pose.
 * Inherits smooth interpolation logic from arms_controller_common::StateMoveJ.
 * WBC can only be entered from this state.
 * FSM transitions out:
 *   cmd 100 → HOME
 *   cmd 101 → HOLD
 *   cmd 103 → WBC (mapped to OCS2 in FSMStateName)
 */
class StateWork : public arms_controller_common::StateMoveJ
{
public:
    StateWork(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
              std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr,
              const std::vector<std::string>& joint_names = {})
        : arms_controller_common::StateMoveJ(ctrl_interfaces, node, joint_names)
    {
        // StateMoveJ sets state_name = MOVEJ; override to WORK so the FSM
        // update() loop does not see WORK != MOVEJ and re-enter every cycle.
        state_name        = arms_controller_common::FSMStateName::WORK;
        state_name_string = "WORK";
    }

    void setWorkPosition(const std::vector<double>& work_pos) { work_pos_ = work_pos; }

    void enter() override;
    arms_controller_common::FSMStateName checkChange() override;

private:
    std::vector<double> work_pos_;
};

} // namespace ocs2_wbc_controller
