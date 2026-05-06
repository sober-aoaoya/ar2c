#pragma once

#include <memory>

#include <arms_controller_common/FSM/StateHold.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ee_6d_track_controller
{
    class StateHold : public arms_controller_common::StateHold
    {
    public:
        StateHold(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr,
                  std::shared_ptr<arms_controller_common::GravityCompensation> gravity_compensation = nullptr)
            : arms_controller_common::StateHold(ctrl_interfaces, node, gravity_compensation)
        {
        }

        arms_controller_common::FSMStateName checkChange() override;
    };
}
