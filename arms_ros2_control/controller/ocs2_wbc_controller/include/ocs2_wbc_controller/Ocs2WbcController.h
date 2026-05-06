#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <arms_controller_common/CtrlInterfaces.h>
#include <arms_controller_common/FSM/FSMState.h>

#include "ocs2_wbc_controller/control/CtrlComponent.h"
#include "ocs2_wbc_controller/FSM/StateHome.h"
#include "ocs2_wbc_controller/FSM/StateHold.h"
#include "ocs2_wbc_controller/FSM/StateWork.h"
#include "ocs2_wbc_controller/FSM/StateWBC.h"

namespace ocs2_wbc_controller
{

using FSMState     = arms_controller_common::FSMState;
using FSMStateName = arms_controller_common::FSMStateName;
using FSMMode      = arms_controller_common::FSMMode;
using CtrlInterfaces = arms_controller_common::CtrlInterfaces;

struct FSMStateList
{
    std::shared_ptr<FSMState> invalid;
    std::shared_ptr<StateHome>  home;
    std::shared_ptr<StateHold>  hold;
    std::shared_ptr<StateWork>  work;
    std::shared_ptr<StateWBC>   wbc;
};

class Ocs2WbcController final : public controller_interface::ControllerInterface
{
public:
    Ocs2WbcController() = default;
    ~Ocs2WbcController() override = default;

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;
    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;
    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;
    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;
    controller_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State& previous_state) override;
    controller_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration()   const override;
    controller_interface::return_type update(const rclcpp::Time& time,
                                             const rclcpp::Duration& period) override;

private:
    std::shared_ptr<FSMState> getNextState(FSMStateName name) const;

    // ROS parameters
    std::string              command_prefix_;
    std::vector<std::string> joint_names_;
    std::vector<std::string> command_interface_types_;
    std::vector<std::string> state_interface_types_;
    std::vector<double>      home_pos_;
    std::vector<double>      work_pos_;
    std::string              base_frame_;
    std::string              ee_frame_;
    double                   kp_wbc_{0.0};
    double                   kd_wbc_{0.0};

    // Hardware interfaces
    CtrlInterfaces ctrl_interfaces_;

    // Interface maps (populated in on_activate)
    std::unordered_map<std::string,
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>*>
    command_interface_map_{
        {"position", &ctrl_interfaces_.joint_position_command_interface_},
        {"velocity", &ctrl_interfaces_.joint_velocity_command_interface_},
        {"effort",   &ctrl_interfaces_.joint_force_command_interface_},
        {"kp",       &ctrl_interfaces_.joint_kp_command_interface_},
        {"kd",       &ctrl_interfaces_.joint_kd_command_interface_},
    };
    std::unordered_map<std::string,
        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>*>
    state_interface_map_{
        {"position", &ctrl_interfaces_.joint_position_state_interface_},
        {"velocity", &ctrl_interfaces_.joint_velocity_state_interface_},
        {"effort",   &ctrl_interfaces_.joint_force_state_interface_},
    };

    // FSM
    FSMStateList            state_list_;
    std::shared_ptr<FSMState> current_state_;
    std::shared_ptr<FSMState> next_state_;
    FSMStateName            next_state_name_{FSMStateName::INVALID};
    FSMMode                 mode_{FSMMode::NORMAL};

    // WBC component
    std::shared_ptr<CtrlComponent> ctrl_component_;

    // ROS subscriptions
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr  fsm_command_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
};

} // namespace ocs2_wbc_controller
