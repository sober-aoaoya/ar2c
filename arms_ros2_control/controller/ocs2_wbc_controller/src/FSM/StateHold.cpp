#include "ocs2_wbc_controller/FSM/StateHold.h"

namespace ocs2_wbc_controller
{

arms_controller_common::FSMStateName StateHold::checkChange()
{
    switch (ctrl_interfaces_.fsm_command_)
    {
    case 100:  // HOME
        return arms_controller_common::FSMStateName::HOME;
    case 102:  // WORK
        return arms_controller_common::FSMStateName::WORK;
    default:
        return arms_controller_common::FSMStateName::HOLD;
    }
}

} // namespace ocs2_wbc_controller
