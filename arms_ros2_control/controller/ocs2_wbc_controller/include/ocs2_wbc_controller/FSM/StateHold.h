#pragma once

#include <arms_controller_common/FSM/StateHold.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ocs2_wbc_controller
{

/**
 * HOLD state: latches and holds the current joint positions.
 * Inherits from arms_controller_common::StateHold.
 * FSM transitions out:
 *   cmd 100 → HOME
 *   cmd 102 → WORK
 */
class StateHold : public arms_controller_common::StateHold
{
public:
    StateHold(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
              std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr)
        : arms_controller_common::StateHold(ctrl_interfaces, node)
    {}

    arms_controller_common::FSMStateName checkChange() override;
};

} // namespace ocs2_wbc_controller
