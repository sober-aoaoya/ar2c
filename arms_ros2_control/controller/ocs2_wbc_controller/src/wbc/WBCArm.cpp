#include "ocs2_wbc_controller/wbc/WBCArm.h"

namespace ocs2_wbc_controller
{

WBCArm::WBCArm(ArmModelAdapter& adapter, const ArmModelInfo& info, const WbcConfig& config)
    : WBCBase(adapter, info, config)
    , q_des_(vector_t::Zero(n_))
    , dq_des_(vector_t::Zero(n_))
    , prior_(vector_t::Zero(num_decision_vars_))
{
    enable_force_task_ = config.enable_force_task;
}

// ----- command setters -----
void WBCArm::setEEPoseCommand(const vector3_t& p_des, const quaternion_t& R_des)
{
    p_des_ = p_des;
    R_des_ = R_des;
}

void WBCArm::setEETwistCommand(const vector3_t& v_lin, const vector3_t& v_ang)
{
    v_des_lin_ = v_lin;
    v_des_ang_ = v_ang;
}

void WBCArm::setEEWrenchCommand(const vector6_t& wrench)
{
    wrench_des_ = wrench;
}

void WBCArm::setMeasuredWrench(const vector6_t& wrench)
{
    wrench_measured_ = wrench;
}

void WBCArm::setJointDesired(const vector_t& q_des, const vector_t& dq_des)
{
    q_des_  = q_des;
    dq_des_ = dq_des;
}

void WBCArm::setPrior(const vector_t& prior)
{
    prior_     = prior;
    has_prior_ = true;
}

// ---------------------------------------------------------------------------
// formulateConstraints
// ---------------------------------------------------------------------------
Task WBCArm::formulateConstraints(scalar_t /*period*/)
{
    Task constraints = formulateFixedBaseEomTask()
                     + formulateTorqueLimitsTask();

    if (!enable_force_task_)
    {
        // No contact assumed -> constrain F_ee to zero
        matrix_t a = matrix_t::Zero(6, num_decision_vars_);
        a.block(0, n_, 6, 6) = matrix_t::Identity(6, 6);
        constraints = constraints + Task(a, vector_t::Zero(6), matrix_t(), vector_t());
    }

    return constraints;
}

// ---------------------------------------------------------------------------
// formulateWeightedTasks
// ---------------------------------------------------------------------------
Task WBCArm::formulateWeightedTasks(scalar_t /*period*/)
{
    const WbcGains&   g = config_.gains;
    const WbcWeights& w = config_.weights;

    // Build per-joint PD gains (use per-joint arrays if size matches, else scalar)
    vector_t kp_j(n_), kd_j(n_);
    if (static_cast<size_t>(g.kp_joint.size()) == n_)
        kp_j = g.kp_joint;
    else
        kp_j.setConstant(g.kp_joint.size() > 0 ? g.kp_joint(0) : 200.0);

    if (static_cast<size_t>(g.kd_joint.size()) == n_)
        kd_j = g.kd_joint;
    else
        kd_j.setConstant(g.kd_joint.size() > 0 ? g.kd_joint(0) : 10.0);

    // EE pose/twist tracking — split into position (linear, rows 0-2) and
    // orientation (angular, rows 3-5) so they can carry different weights.
    // This prevents an infeasible/undesired orientation target from stealing
    // control authority that should drive position convergence.
    Task eeFullTask = formulateEETrackingTask(
        p_des_, R_des_, v_des_lin_, v_des_ang_,
        g.ee_pos_kp, g.ee_pos_kd,
        g.ee_ori_kp, g.ee_ori_kd);

    // Position sub-task (rows 0-2)
    Task eePosTask{eeFullTask.a_.topRows(3),
                   eeFullTask.b_.head(3),
                   matrix_t(), vector_t()};
    // Orientation sub-task (rows 3-5)
    Task eeOriTask{eeFullTask.a_.bottomRows(3),
                   eeFullTask.b_.tail(3),
                   matrix_t(), vector_t()};

    Task eeTrackTask = eePosTask * w.ee_pose + eeOriTask * w.ee_ori;

    // Joint PD regularization
    Task jointPDTask = formulateJointPDTask(q_des_, dq_des_, kp_j, kd_j) * w.joint_pd;

    // Regularization tasks
    Task ddqReg = formulateDdqRegTask() * w.ddq_reg;
    Task tauReg = formulateTauRegTask() * w.tau_reg;
    Task fcReg  = formulateFcRegTask()  * w.fc_reg;

    Task result = eeTrackTask + jointPDTask + ddqReg + tauReg + fcReg;

    // EE wrench (optional, when force task enabled)
    if (enable_force_task_)
    {
        vector6_t wrench_target = wrench_des_;
        if (config_.use_wrench_feedback)
        {
            // Simple P-feedback of measured wrench error
            vector6_t err = wrench_des_ - wrench_measured_;
            vector6_t fb;
            fb.head<3>() = err.head<3>() * g.ee_force_kp;
            fb.tail<3>() = err.tail<3>() * g.ee_torque_kp;
            wrench_target += fb;
        }
        vector6_t sub_weights = vector6_t::Ones();
        result = result + formulateEEWrenchTask(wrench_target, sub_weights) * w.ee_wrench;
    }

    // Prior task (optional)
    if (has_prior_ && w.prior > 0.0)
    {
        result = result + formulatePriorTask(prior_) * w.prior;
    }

    return result;
}

} // namespace ocs2_wbc_controller
