#pragma once

#include <memory>
#include <vector>

#include <arms_controller_common/FSM/StateMoveJ.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ee_6d_track_controller
{
    class StateWork : public arms_controller_common::StateMoveJ
    {
    public:
        StateWork(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = nullptr,
                  const std::vector<std::string>& joint_names = {})
            : arms_controller_common::StateMoveJ(ctrl_interfaces, node, joint_names)
        {
        }

        void setWorkPosition(const std::vector<double>& work_pos) { work_pos_ = work_pos; }
        void enter() override;
        arms_controller_common::FSMStateName checkChange() override;

    private:
        std::vector<double> work_pos_;
    };
}
