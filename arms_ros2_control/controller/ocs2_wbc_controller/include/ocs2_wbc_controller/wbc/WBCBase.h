#pragma once

#include <memory>
#include <qpOASES.hpp>

#include <ocs2_wbc_controller/wbc/Task.h>
#include <ocs2_wbc_controller/control/WbcParams.h>
#include <ocs2_wbc_controller/interface/ArmModelAdapter.h>

namespace ocs2_wbc_controller
{

/**
 * Fixed-Base Arm WBC – Base class.
 *
 * Decision variables:  x = [ddq(n), F_ee(6), tau(n)]   dim = 2n + 6
 *
 * Fixed-base EoM (hard equality constraint):
 *   M * ddq  -  J_ee^T * F_ee  -  tau  =  -nle
 *   =>  [M | -J_ee^T | -I] * x = -nle      (n rows)
 *
 * Subclasses implement formulateConstraints() and formulateWeightedTasks().
 */
class WBCBase
{
public:
    WBCBase(ArmModelAdapter& adapter, const ArmModelInfo& info,
            const WbcConfig& config);
    virtual ~WBCBase() = default;

    /**
     * Solve the QP.
     *
     * @param rbdStateMeasured  [q(n), dq(n)]   (2*n = 12 for Z1)
     * @param period            control period in seconds
     * @param result            output solution x = [ddq, F_ee, tau]
     * @return true if QP succeeded
     */
    bool solve(const vector_t& rbdStateMeasured, scalar_t period, vector_t& result);

    size_t getNumDecisionVars() const { return num_decision_vars_; }

    const vector_t& getSolution() const { return solution_; }

protected:
    virtual Task formulateConstraints(scalar_t period) = 0;
    virtual Task formulateWeightedTasks(scalar_t period) = 0;

    void updateMeasured(const vector_t& rbdStateMeasured);

    // ----- common task formulas -----
    /** Fixed-base EoM: [M | -J_ee^T | -I] * x = -nle  (hard equality) */
    Task formulateFixedBaseEomTask();

    /** Torque box constraint: |tau| <= torque_limits */
    Task formulateTorqueLimitsTask();

    /** Soft task: ddq → kp*(q_des-q) + kd*(dq_des-dq) */
    Task formulateJointPDTask(const vector_t& q_des, const vector_t& dq_des,
                              const vector_t& kp, const vector_t& kd);

    /** Soft task: J*ddq = a_ee_des - dJ*dq  (6 x n block in a) */
    Task formulateEETrackingTask(const vector3_t& p_des,
                                 const quaternion_t& R_des,
                                 const vector3_t& v_des_lin,
                                 const vector3_t& v_des_ang,
                                 double kp_pos, double kd_pos,
                                 double kp_ori, double kd_ori);

    /** Soft task: F_ee = F_desired (6 rows) */
    Task formulateEEWrenchTask(const vector6_t& wrench_des,
                               const vector6_t& sub_weights);

    /** Soft task: x = prior */
    Task formulatePriorTask(const vector_t& prior);

    /** Soft regularization: variable_block -> 0 */
    Task formulateDdqRegTask();
    Task formulateTauRegTask();
    Task formulateFcRegTask();

    // ----- state shared with subclass -----
    ArmModelAdapter& adapter_;
    const ArmModelInfo& info_;
    const WbcConfig& config_;

    size_t n_;                  // dof (6 for Z1)
    size_t num_decision_vars_;  // 2*n + 6

    vector_t q_measured_;
    vector_t v_measured_;

    vector_t solution_;
};

} // namespace ocs2_wbc_controller
