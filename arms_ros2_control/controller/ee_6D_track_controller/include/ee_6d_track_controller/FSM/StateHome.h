#pragma once

#include <memory>

#include <arms_controller_common/FSM/StateHome.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ee_6d_track_controller
{
    class StateHome : public arms_controller_common::StateHome
    {
    public:
        StateHome(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                  std::shared_ptr<arms_controller_common::GravityCompensation> gravity_compensation = nullptr,
                  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr)
            : arms_controller_common::StateHome(ctrl_interfaces, gravity_compensation, node)
        {
        }

        arms_controller_common::FSMStateName checkChange() override;
    };
}
