#include "ocs2_wbc_controller/wbc/DynamicsProjection.h"

namespace ocs2_wbc_controller
{

DynamicsProjection::DynamicsProjection(ArmModelAdapter& adapter,
                                       const ArmModelInfo& info,
                                       const WbcConfig& config)
    : WBCBase(adapter, info, config)
    , q_des_(vector_t::Zero(n_))
    , dq_des_(vector_t::Zero(n_))
{}

void DynamicsProjection::setJointDesired(const vector_t& q_des, const vector_t& dq_des)
{
    q_des_  = q_des;
    dq_des_ = dq_des;
}

vector_t DynamicsProjection::computePrior(const vector_t& rbdStateMeasured, scalar_t period)
{
    vector_t result;
    solve(rbdStateMeasured, period, result);
    return result;
}

Task DynamicsProjection::formulateConstraints(scalar_t /*period*/)
{
    // EoM + torque limits; always zero out F_ee (no EE contact in prior)
    Task zeroFc;
    {
        matrix_t a = matrix_t::Zero(6, num_decision_vars_);
        a.block(0, n_, 6, 6) = matrix_t::Identity(6, 6);
        zeroFc = Task(a, vector_t::Zero(6), matrix_t(), vector_t());
    }
    return formulateFixedBaseEomTask()
         + formulateTorqueLimitsTask()
         + zeroFc;
}

Task DynamicsProjection::formulateWeightedTasks(scalar_t /*period*/)
{
    const WbcGains&   g = config_.gains;
    const WbcWeights& w = config_.weights;

    vector_t kp_j(n_), kd_j(n_);
    if (static_cast<size_t>(g.kp_joint.size()) == n_)
        kp_j = g.kp_joint;
    else
        kp_j.setConstant(g.kp_joint.size() > 0 ? g.kp_joint(0) : 200.0);
    if (static_cast<size_t>(g.kd_joint.size()) == n_)
        kd_j = g.kd_joint;
    else
        kd_j.setConstant(g.kd_joint.size() > 0 ? g.kd_joint(0) : 10.0);

    return formulateJointPDTask(q_des_, dq_des_, kp_j, kd_j) * w.joint_pd
         + formulateDdqRegTask() * w.ddq_reg
         + formulateTauRegTask() * w.tau_reg
         + formulateFcRegTask()  * w.fc_reg;
}

} // namespace ocs2_wbc_controller
