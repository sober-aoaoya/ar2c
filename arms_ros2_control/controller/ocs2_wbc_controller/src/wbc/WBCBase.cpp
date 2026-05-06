#include "ocs2_wbc_controller/wbc/WBCBase.h"

#include <pinocchio/spatial/explog.hpp>
#include <stdexcept>

namespace ocs2_wbc_controller
{

WBCBase::WBCBase(ArmModelAdapter& adapter,
                 const ArmModelInfo& info,
                 const WbcConfig& config)
    : adapter_(adapter)
    , info_(info)
    , config_(config)
    , n_(info.dof)
    , num_decision_vars_(2 * info.dof + 6)   // [ddq(n), F_ee(6), tau(n)]
    , q_measured_(vector_t::Zero(info.dof))
    , v_measured_(vector_t::Zero(info.dof))
    , solution_(vector_t::Zero(2 * info.dof + 6))
{}

bool WBCBase::solve(const vector_t& rbdStateMeasured, scalar_t period, vector_t& result)
{
    updateMeasured(rbdStateMeasured);

    // Constraints (hard equalities / inequalities)
    Task constraints = formulateConstraints(period);
    constraints.prune();
    const size_t numConstraints = static_cast<size_t>(constraints.b_.size() + constraints.f_.size());

    // Cost (soft tasks)
    Task weightedTask = formulateWeightedTasks(period);
    weightedTask.prune();

    const int nv = static_cast<int>(num_decision_vars_);
    const int nc = static_cast<int>(numConstraints);

    // Build qpOASES matrices (row-major)
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
        A(nc, nv), H(nv, nv);

    vector_t lbA(nc), ubA(nc), g(nv);
    H.setZero();
    A.setZero();
    lbA.setZero();
    ubA.setZero();

    // Constraint matrix [equality rows; inequality rows]
    if (constraints.a_.rows() > 0)
        A.topRows(constraints.a_.rows()) = constraints.a_;
    if (constraints.d_.rows() > 0)
        A.bottomRows(constraints.d_.rows()) = constraints.d_;

    const int neq  = static_cast<int>(constraints.b_.size());
    const int nineq= static_cast<int>(constraints.f_.size());
    if (neq > 0)
    {
        lbA.head(neq) = constraints.b_;
        ubA.head(neq) = constraints.b_;
    }
    if (nineq > 0)
    {
        lbA.tail(nineq).setConstant(-qpOASES::INFTY);
        ubA.tail(nineq) = constraints.f_;
    }

    // Hessian  H = W^T * W  (symmetric positive semi-definite)
    H.selfadjointView<Eigen::Upper>().rankUpdate(weightedTask.a_.transpose());
    H.template triangularView<Eigen::Lower>() = H.transpose();
    // Regularize for numerical stability
    H.diagonal().array() += config_.qp.hessian_regularization;

    g = -weightedTask.a_.transpose() * weightedTask.b_;

    // Solve QP
    qpOASES::QProblem qp(nv, nc);
    qpOASES::Options opts;
    opts.setToMPC();
    opts.printLevel          = qpOASES::PL_NONE;
    opts.enableEqualities    = qpOASES::BT_TRUE;
    qp.setOptions(opts);

    int nWsr = config_.qp.max_iteration;
    qpOASES::returnValue rv = qp.init(H.data(), g.data(), A.data(),
                                      nullptr, nullptr,
                                      lbA.data(), ubA.data(), nWsr);
    if (rv != qpOASES::SUCCESSFUL_RETURN)
    {
        result = solution_;
        return false;
    }

    qpOASES::returnValue rv2 = qp.getPrimalSolution(solution_.data());
    if (rv2 != qpOASES::SUCCESSFUL_RETURN)
    {
        result = solution_;
        return false;
    }

    result = solution_;
    return true;
}

void WBCBase::updateMeasured(const vector_t& rbdStateMeasured)
{
    // rbdStateMeasured = [q(n), dq(n)]
    q_measured_ = rbdStateMeasured.head(n_);
    v_measured_ = rbdStateMeasured.tail(n_);

    adapter_.updateKinematicsAndDynamics(q_measured_, v_measured_);
}

// ---------------------------------------------------------------------------
// Common task formulas
// ---------------------------------------------------------------------------

Task WBCBase::formulateFixedBaseEomTask()
{
    const auto& M   = adapter_.armMassMatrix();       // n x n (arm-joint sub-block)
    const auto& nle = adapter_.armNonLinearEffects(); // n (arm-joint sub-block)
    const auto& J   = adapter_.eeJacobian(); // 6 x n

    // [M | -J^T | -I] * [ddq; F_ee; tau] = -nle
    matrix_t a(n_, num_decision_vars_);
    a.setZero();
    a.block(0, 0,  n_, n_) = M;
    a.block(0, n_, n_, 6)  = -J.transpose();
    a.block(0, n_ + 6, n_, n_) = -matrix_t::Identity(n_, n_);

    vector_t b = -nle;
    return {a, b, matrix_t(), vector_t()};
}

Task WBCBase::formulateTorqueLimitsTask()
{
    const vector_t& lim = info_.torque_limits;
    // tau block starts at index n_ + 6
    // +tau <= lim   =>   d * x <= f
    // -tau <= lim
    matrix_t d = matrix_t::Zero(2 * n_, num_decision_vars_);
    d.block(0,  n_ + 6, n_, n_) =  matrix_t::Identity(n_, n_);
    d.block(n_, n_ + 6, n_, n_) = -matrix_t::Identity(n_, n_);
    vector_t f(2 * n_);
    f.head(n_) = lim;
    f.tail(n_) = lim;
    return {matrix_t(), vector_t(), d, f};
}

Task WBCBase::formulateJointPDTask(const vector_t& q_des, const vector_t& dq_des,
                                    const vector_t& kp,    const vector_t& kd)
{
    // ddq = kp*(q_des-q) + kd*(dq_des-dq)
    matrix_t a = matrix_t::Zero(n_, num_decision_vars_);
    a.block(0, 0, n_, n_) = matrix_t::Identity(n_, n_);
    vector_t b = kp.cwiseProduct(q_des  - q_measured_)
               + kd.cwiseProduct(dq_des - v_measured_);
    return {a, b, matrix_t(), vector_t()};
}

Task WBCBase::formulateEETrackingTask(const vector3_t& p_des,
                                       const quaternion_t& R_des,
                                       const vector3_t& v_des_lin,
                                       const vector3_t& v_des_ang,
                                       double kp_pos, double kd_pos,
                                       double kp_ori, double kd_ori)
{
    const matrix_t& J  = adapter_.eeJacobian();
    const matrix_t& dJ = adapter_.eeJacobianDot();

    const vector3_t p_meas = adapter_.eePosition();
    const vector3_t v_lin  = adapter_.eeLinearVelocity();
    const vector3_t v_ang  = adapter_.eeAngularVelocity();
    const Eigen::Matrix3d R_meas = adapter_.eeRotation();

    // Orientation error via pinocchio::log3
    const Eigen::Matrix3d R_err = R_des.toRotationMatrix() * R_meas.transpose();
    const vector3_t ori_err     = pinocchio::log3(R_err);

    vector6_t a_des;
    a_des.head<3>() = kp_pos * (p_des - p_meas) + kd_pos * (v_des_lin - v_lin);
    a_des.tail<3>() = kp_ori * ori_err           + kd_ori * (v_des_ang - v_ang);

    // J * ddq  =  a_des  -  dJ * v
    matrix_t a = matrix_t::Zero(6, num_decision_vars_);
    a.block(0, 0, 6, n_) = J;
    vector_t b = a_des - dJ * v_measured_;

    return {a, b, matrix_t(), vector_t()};
}

Task WBCBase::formulateEEWrenchTask(const vector6_t& wrench_des,
                                     const vector6_t& sub_weights)
{
    // F_ee = wrench_des
    matrix_t a = matrix_t::Zero(6, num_decision_vars_);
    a.block(0, n_, 6, 6) = matrix_t::Identity(6, 6);
    vector_t b = wrench_des;
    a = sub_weights.asDiagonal() * a;
    b = sub_weights.cwiseProduct(b);
    return {a, b, matrix_t(), vector_t()};
}

Task WBCBase::formulatePriorTask(const vector_t& prior)
{
    matrix_t a = matrix_t::Identity(num_decision_vars_, num_decision_vars_);
    return {a, prior, matrix_t(), vector_t()};
}

Task WBCBase::formulateDdqRegTask()
{
    matrix_t a = matrix_t::Zero(n_, num_decision_vars_);
    a.block(0, 0, n_, n_) = matrix_t::Identity(n_, n_);
    return {a, vector_t::Zero(n_), matrix_t(), vector_t()};
}

Task WBCBase::formulateTauRegTask()
{
    matrix_t a = matrix_t::Zero(n_, num_decision_vars_);
    a.block(0, n_ + 6, n_, n_) = matrix_t::Identity(n_, n_);
    return {a, vector_t::Zero(n_), matrix_t(), vector_t()};
}

Task WBCBase::formulateFcRegTask()
{
    matrix_t a = matrix_t::Zero(6, num_decision_vars_);
    a.block(0, n_, 6, 6) = matrix_t::Identity(6, 6);
    return {a, vector_t::Zero(6), matrix_t(), vector_t()};
}

} // namespace ocs2_wbc_controller
