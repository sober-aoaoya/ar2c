#include "ee_6d_track_controller/FSM/StateHome.h"

namespace ee_6d_track_controller
{
    arms_controller_common::FSMStateName StateHome::checkChange()
    {
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 2:
            return arms_controller_common::FSMStateName::HOLD;
        case 4:
            return arms_controller_common::FSMStateName::WORK;
        default:
            return arms_controller_common::FSMStateName::HOME;
        }
    }
}
