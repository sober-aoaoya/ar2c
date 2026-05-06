#include "ocs2_wbc_controller/FSM/StateWork.h"

namespace ocs2_wbc_controller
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
    case 100:  // HOME
        return arms_controller_common::FSMStateName::HOME;
    case 101:  // HOLD
        return arms_controller_common::FSMStateName::HOLD;
    case 103:  // WBC – use OCS2 as proxy in FSMStateName
        return arms_controller_common::FSMStateName::OCS2;
    default:
        return arms_controller_common::FSMStateName::WORK;
    }
}

} // namespace ocs2_wbc_controller
