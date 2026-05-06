#pragma once

#include <ocs2_wbc_controller/wbc/WBCBase.h>

namespace ocs2_wbc_controller
{

/**
 * Arm-specific WBC inheriting from WBCBase.
 *
 * Constraints:
 *   - Fixed-base EoM (hard equality)
 *   - Torque limits (hard inequality)
 *   - When force task disabled: F_ee = 0  (hard equality, no contact assumed)
 *
 * Weighted tasks (soft):
 *   - EE pose+velocity tracking (high weight)
 *   - Joint PD regularization
 *   - EE wrench tracking (optional, enable_force_task)
 *   - Prior from DynamicsProjection (optional)
 *   - ddq / tau / fc regularization (low weight)
 */
class WBCArm : public WBCBase
{
public:
    WBCArm(ArmModelAdapter& adapter, const ArmModelInfo& info, const WbcConfig& config);
    ~WBCArm() override = default;

    // ----- command setters called by CtrlComponent each cycle -----
    void setEEPoseCommand(const vector3_t& p_des, const quaternion_t& R_des);
    void setEETwistCommand(const vector3_t& v_lin, const vector3_t& v_ang);
    void setEEWrenchCommand(const vector6_t& wrench);
    void setMeasuredWrench(const vector6_t& wrench);   // from sensor
    void setJointDesired(const vector_t& q_des, const vector_t& dq_des);
    void setPrior(const vector_t& prior);

    void enableForceTask(bool enable) { enable_force_task_ = enable; }
    bool isForceTaskEnabled() const   { return enable_force_task_; }

protected:
    Task formulateConstraints(scalar_t period) override;
    Task formulateWeightedTasks(scalar_t period) override;

private:
    // EE command targets
    vector3_t   p_des_{vector3_t::Zero()};
    quaternion_t R_des_{quaternion_t::Identity()};
    vector3_t   v_des_lin_{vector3_t::Zero()};
    vector3_t   v_des_ang_{vector3_t::Zero()};
    vector6_t   wrench_des_{vector6_t::Zero()};
    vector6_t   wrench_measured_{vector6_t::Zero()};

    // Joint desired (for PD regularization)
    vector_t    q_des_;
    vector_t    dq_des_;

    // Prior from DynamicsProjection
    vector_t    prior_;
    bool        has_prior_ = false;

    bool        enable_force_task_ = false;
};

} // namespace ocs2_wbc_controller
