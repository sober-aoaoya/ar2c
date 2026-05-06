#pragma once

#include <ocs2_wbc_controller/wbc/WBCBase.h>

namespace ocs2_wbc_controller
{

/**
 * Simplified QP that produces a "prior" solution for WBCArm.
 *
 * This solves a reduced problem:
 *   - Hard:  Fixed-base EoM + Torque limits
 *   - Soft:  Joint PD task  (τ → kp*(q_des-q) + kd*(dq_des-dq))
 *            F_ee = 0  (no contact force in prior)
 *            ddq/tau/fc regularization
 *
 * The resulting full 18-dim solution is used as the prior_ in WBCArm.
 */
class DynamicsProjection : public WBCBase
{
public:
    DynamicsProjection(ArmModelAdapter& adapter, const ArmModelInfo& info,
                       const WbcConfig& config);
    ~DynamicsProjection() override = default;

    void setJointDesired(const vector_t& q_des, const vector_t& dq_des);

    /**
     * Convenience: run WBCBase::solve then return solution.
     * @return full 18-dim prior vector (same layout as WBCArm decision variables)
     */
    vector_t computePrior(const vector_t& rbdStateMeasured, scalar_t period);

protected:
    Task formulateConstraints(scalar_t period) override;
    Task formulateWeightedTasks(scalar_t period) override;

private:
    vector_t q_des_;
    vector_t dq_des_;
};

} // namespace ocs2_wbc_controller
