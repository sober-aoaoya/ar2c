#include "ocs2_wbc_controller/FSM/StateHome.h"

namespace ocs2_wbc_controller
{

arms_controller_common::FSMStateName StateHome::checkChange()
{
    // switch_command_base = 100
    switch (ctrl_interfaces_.fsm_command_)
    {
    case 101:  // HOLD
        return arms_controller_common::FSMStateName::HOLD;
    case 102:  // WORK
        return arms_controller_common::FSMStateName::WORK;
    default:
        return arms_controller_common::FSMStateName::HOME;
    }
}

} // namespace ocs2_wbc_controller
