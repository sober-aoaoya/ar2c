#pragma once

#include <arms_controller_common/FSM/StateHome.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ocs2_wbc_controller
{

/**
 * HOME state: interpolates arm joints to home position (all zeros).
 * Inherits smooth interpolation logic from arms_controller_common::StateHome.
 * FSM transitions out:
 *   cmd 101 → HOLD
 *   cmd 102 → WORK
 */
class StateHome : public arms_controller_common::StateHome
{
public:
    StateHome(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
              std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr)
        : arms_controller_common::StateHome(ctrl_interfaces, nullptr, node)
    {}

    arms_controller_common::FSMStateName checkChange() override;
};

} // namespace ocs2_wbc_controller
