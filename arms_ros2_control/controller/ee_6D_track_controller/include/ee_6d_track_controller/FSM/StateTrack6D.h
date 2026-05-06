#pragma once

#include <memory>
#include <vector>

#include <arms_controller_common/FSM/FSMState.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "ee_6d_track_controller/control/CtrlComponent.h"

namespace ee_6d_track_controller
{
    class StateTrack6D : public arms_controller_common::FSMState
    {
    public:
        StateTrack6D(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                     std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
                     std::shared_ptr<CtrlComponent> ctrl_component);

        void enter() override;
        void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
        void exit() override;
        arms_controller_common::FSMStateName checkChange() override;

    private:
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
        std::shared_ptr<CtrlComponent> ctrl_component_;
    };
}
