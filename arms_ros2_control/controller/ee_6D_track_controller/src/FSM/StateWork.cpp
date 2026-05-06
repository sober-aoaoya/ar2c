#include "ee_6d_track_controller/FSM/StateWork.h"

namespace ee_6d_track_controller
{
    void StateWork::enter()
    {
        arms_controller_common::StateMoveJ::enter();
        if (!work_pos_.empty())
        {
            setTargetPosition(work_pos_);
        }
    }

    arms_controller_common::FSMStateName StateWork::checkChange()
    {
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 1:
            return arms_controller_common::FSMStateName::HOME;
        case 2:
            return arms_controller_common::FSMStateName::HOLD;
        case 3:
            return arms_controller_common::FSMStateName::TRACK6D;
        default:
            return arms_controller_common::FSMStateName::WORK;
        }
    }
}
