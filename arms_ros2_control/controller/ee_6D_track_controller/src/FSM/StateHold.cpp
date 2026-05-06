#include "ee_6d_track_controller/FSM/StateHold.h"

namespace ee_6d_track_controller
{
    arms_controller_common::FSMStateName StateHold::checkChange()
    {
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 1:
            return arms_controller_common::FSMStateName::HOME;
        case 4:
            return arms_controller_common::FSMStateName::WORK;
        default:
            return arms_controller_common::FSMStateName::HOLD;
        }
    }
}
