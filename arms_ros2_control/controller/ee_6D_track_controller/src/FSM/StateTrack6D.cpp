#include "ee_6d_track_controller/FSM/StateTrack6D.h"

namespace ee_6d_track_controller
{
    StateTrack6D::StateTrack6D(arms_controller_common::CtrlInterfaces& ctrl_interfaces,
                               std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
                               std::shared_ptr<CtrlComponent> ctrl_component)
        : FSMState(arms_controller_common::FSMStateName::TRACK6D, "6d_track", ctrl_interfaces),
          node_(std::move(node)),
          ctrl_component_(std::move(ctrl_component))
    {
    }

    void StateTrack6D::enter()
    {
        if (!ctrl_component_)
        {
            return;
        }
        std::vector<double> current_joint_pos;
        current_joint_pos.reserve(ctrl_interfaces_.joint_position_state_interface_.size());
        for (const auto& interface : ctrl_interfaces_.joint_position_state_interface_)
        {
            current_joint_pos.push_back(interface.get().get_value());
        }
        // 进入 6DTrack 时，将目标锁定到当前末端位姿，避免跳变
        ctrl_component_->resetTargetToCurrent(current_joint_pos);
    }

    void StateTrack6D::run(const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
    {
        if (!ctrl_component_ || !ctrl_component_->ready())
        {
            return;
        }

        std::vector<double> current_joint_pos;
        current_joint_pos.reserve(ctrl_interfaces_.joint_position_state_interface_.size());
        for (const auto& interface : ctrl_interfaces_.joint_position_state_interface_)
        {
            current_joint_pos.push_back(interface.get().get_value());
        }

        // 先按输入增量积分目标位姿，再做一步 IK
        ctrl_component_->integrateTarget(period.seconds());

        std::vector<double> joint_command;
        if (!ctrl_component_->solveIkStep(current_joint_pos, joint_command))
        {
            return;
        }

        for (size_t i = 0; i < ctrl_interfaces_.joint_position_command_interface_.size() && i < joint_command.size(); ++i)
        {
            ctrl_interfaces_.setJointPositionCommand(i, joint_command[i]);
        }
    }

    void StateTrack6D::exit()
    {
        if (!ctrl_component_ || !node_)
        {
            return;
        }
        if (!node_->has_parameter("work_pos"))
        {
            return;
        }
        const auto work_pos = node_->get_parameter("work_pos").as_double_array();
        if (work_pos.empty())
        {
            return;
        }
        // 退出 6DTrack 时，目标回到 WORK 对应末端位姿
        ctrl_component_->resetTargetToCurrent(work_pos);
    }

    arms_controller_common::FSMStateName StateTrack6D::checkChange()
    {
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 1:
            return arms_controller_common::FSMStateName::HOME;
        case 2:
            return arms_controller_common::FSMStateName::HOLD;
        case 4:
            return arms_controller_common::FSMStateName::WORK;
        default:
            return arms_controller_common::FSMStateName::TRACK6D;
        }
    }
}
