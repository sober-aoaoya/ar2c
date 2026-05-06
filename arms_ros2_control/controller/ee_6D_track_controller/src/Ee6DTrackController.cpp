#include "ee_6d_track_controller/Ee6DTrackController.h"

#include <algorithm>

#include <arms_controller_common/FSM/StateHome.h>
#include "ee_6d_track_controller/FSM/StateHome.h"
#include "ee_6d_track_controller/FSM/StateHold.h"
#include "ee_6d_track_controller/FSM/StateTrack6D.h"
#include "ee_6d_track_controller/FSM/StateWork.h"

namespace ee_6d_track_controller
{
    using config_type = controller_interface::interface_configuration_type;

    controller_interface::InterfaceConfiguration Ee6DTrackController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};
        conf.names.reserve(joint_names_.size() * command_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : command_interface_types_)
            {
                if (!command_prefix_.empty())
                {
                    conf.names.push_back(command_prefix_ + "/" + joint_name + "/" + interface_type);
                }
                else
                {
                    conf.names.push_back(joint_name + "/" + interface_type);
                }
            }
        }
        return conf;
    }

    controller_interface::InterfaceConfiguration Ee6DTrackController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};
        conf.names.reserve(joint_names_.size() * state_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : state_interface_types_)
            {
                conf.names.push_back(joint_name + "/" + interface_type);
            }
        }
        return conf;
    }

    controller_interface::return_type Ee6DTrackController::update(const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period)
    {
        // 两阶段 FSM：先运行当前状态，再统一执行状态切换
        if (mode_ == FSMMode::NORMAL)
        {
            current_state_->run(time, period);
            next_state_name_ = current_state_->checkChange();
            if (next_state_name_ != current_state_->state_name)
            {
                mode_ = FSMMode::CHANGE;
                next_state_ = getNextState(next_state_name_);
                RCLCPP_INFO(get_node()->get_logger(), "Switched from %s to %s",
                            current_state_->state_name_string.c_str(), next_state_->state_name_string.c_str());
            }
        }
        else if (mode_ == FSMMode::CHANGE)
        {
            current_state_->exit();
            current_state_ = next_state_;
            current_state_->enter();
            mode_ = FSMMode::NORMAL;
            ctrl_interfaces_.fsm_command_ = 0;
        }

        return controller_interface::return_type::OK;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_init()
    {
        try
        {
            get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);

            command_prefix_ = auto_declare<std::string>("command_prefix", "");
            joint_names_ = auto_declare<std::vector<std::string>>("joints", {});
            command_interface_types_ = auto_declare<std::vector<std::string>>("command_interfaces", {"position"});
            state_interface_types_ = auto_declare<std::vector<std::string>>("state_interfaces", {"position", "velocity"});

            home_pos_ = auto_declare<std::vector<double>>("home_pos", {});
            work_pos_ = auto_declare<std::vector<double>>("work_pos", {});
            base_frame_ = auto_declare<std::string>("base_frame", "world");
            ee_frame_ = auto_declare<std::string>("ee_frame", "ee_1");

            auto_declare<double>("home_duration", 3.0);
            auto_declare<std::string>("home_interpolation_type", "linear");
            auto_declare<double>("home_tanh_scale", 3.0);
            auto_declare<long>("switch_command_base", 100);
            auto_declare<double>("hold_position_threshold", 0.1);
            auto_declare<double>("movej_duration", 2.0);
            auto_declare<std::string>("movej_interpolation_type", "linear");
            auto_declare<double>("movej_tanh_scale", 3.0);
            auto_declare<double>("movej_trajectory_duration", 2.0);
            auto_declare<double>("movej_trajectory_blend_ratio", 0.0);

            auto_declare<std::string>("control_input_topic", "/control_input");
            auto_declare<double>("track6d.linear_scale", 0.2);
            auto_declare<double>("track6d.angular_scale", 1.0);
            auto_declare<bool>("track6d.use_local_frame", true);
            auto_declare<int>("track6d.target_id", 1);
            auto_declare<double>("track6d.position_gain", 2.0);
            auto_declare<double>("track6d.orientation_gain", 2.0);
            auto_declare<double>("track6d.damping", 0.01);
            auto_declare<double>("track6d.max_delta_q", 0.08);
            auto_declare<double>("track6d.axis_length", 0.08);

            ctrl_component_ = std::make_shared<CtrlComponent>(get_node());
            ctrl_component_->setJointNames(joint_names_);

            state_list_.home = std::make_shared<StateHome>(ctrl_interfaces_, nullptr, get_node());
            if (home_pos_.empty() && !joint_names_.empty())
            {
                home_pos_.assign(joint_names_.size(), 0.0);
            }
            state_list_.home->setHomePosition(home_pos_);

            state_list_.hold = std::make_shared<StateHold>(ctrl_interfaces_, get_node());
            state_list_.work = std::make_shared<StateWork>(ctrl_interfaces_, get_node(), joint_names_);
            if (work_pos_.empty() && !home_pos_.empty())
            {
                work_pos_ = home_pos_;
            }
            state_list_.work->setWorkPosition(work_pos_);
            state_list_.track6d = std::make_shared<StateTrack6D>(ctrl_interfaces_, get_node(), ctrl_component_);

            return controller_interface::CallbackReturn::SUCCESS;
        }
        catch (const std::exception& e)
        {
            fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_configure(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        fsm_command_subscription_ = get_node()->create_subscription<std_msgs::msg::Int32>(
            "/fsm_command", 10, [this](const std_msgs::msg::Int32::SharedPtr msg)
            {
                ctrl_interfaces_.fsm_command_ = msg->data;
            });

        ctrl_component_->setupInputSubscription(get_node()->get_parameter("control_input_topic").as_string());

        robot_description_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg)
            {
                ctrl_component_->initializeFromRobotDescription(msg->data, base_frame_, ee_frame_);
            });

        state_list_.work->setupSubscriptions("target_joint_position", false);
        state_list_.work->setupTrajectorySubscription();
        state_list_.work->setupJointTrajectoryService("joint_trajectory_with_para");

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_activate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        ctrl_interfaces_.clear();

        for (auto& interface : command_interfaces_)
        {
            std::string interface_name = interface.get_interface_name();
            if (const size_t pos = interface_name.find('/'); pos != std::string::npos)
            {
                command_interface_map_[interface_name.substr(pos + 1)]->push_back(interface);
            }
            else
            {
                command_interface_map_[interface_name]->push_back(interface);
            }
        }

        for (auto& interface : state_interfaces_)
        {
            state_interface_map_[interface.get_interface_name()]->push_back(interface);
        }

        ctrl_interfaces_.initializeLastSentPositions();

        current_state_ = state_list_.hold;
        current_state_->enter();
        next_state_ = current_state_;
        next_state_name_ = current_state_->state_name;
        mode_ = FSMMode::NORMAL;
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_deactivate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        release_interfaces();
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_cleanup(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_error(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn Ee6DTrackController::on_shutdown(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    std::shared_ptr<FSMState> Ee6DTrackController::getNextState(FSMStateName state_name) const
    {
        switch (state_name)
        {
        case FSMStateName::HOME:
            return state_list_.home;
        case FSMStateName::WORK:
            return state_list_.work;
        case FSMStateName::HOLD:
            return state_list_.hold;
        case FSMStateName::TRACK6D:
            return state_list_.track6d;
        default:
            return state_list_.invalid;
        }
    }
}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(ee_6d_track_controller::Ee6DTrackController, controller_interface::ControllerInterface);
