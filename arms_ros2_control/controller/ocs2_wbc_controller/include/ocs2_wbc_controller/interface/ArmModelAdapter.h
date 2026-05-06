#pragma once

#include <memory>
#include <string>
#include <vector>

#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

#include <ocs2_wbc_controller/control/WbcParams.h>

namespace ocs2_wbc_controller
{

/**
 * Wraps a native Pinocchio fixed-base model (no free-flyer joint).
 * Responsible for:
 *   - Loading the URDF and building the Pinocchio Model/Data pair
 *   - Providing ArmModelInfo (frame IDs, limits)
 *   - Updating kinematics / dynamics from a measured state vector
 *
 * rbdStateMeasured = [q(dof), dq(dof)]  (2*dof = 12 for Z1)
 */
class ArmModelAdapter
{
public:
    ArmModelAdapter() = default;
    ~ArmModelAdapter() = default;

    /**
     * Initialize from a robot_description URDF string.
     *
     * @param urdf_string   Full URDF XML
     * @param base_frame    Fixed root frame name in the URDF (e.g. "world")
     * @param ee_frame      End-effector frame name (e.g. "link06")
     * @param joint_names   Ordered list of actuated joint names (gripper excluded)
     */
    void initializeFromUrdf(const std::string& urdf_string,
                            const std::string& base_frame,
                            const std::string& ee_frame,
                            const std::vector<std::string>& joint_names);

    bool isInitialized() const { return initialized_; }

    // ---- accessors -----
    const pinocchio::Model& model() const { return *model_; }
    pinocchio::Data&        data()        { return *data_; }
    const pinocchio::Data&  data()  const { return *data_; }
    const ArmModelInfo&     info()  const { return info_; }

    /**
     * Run full kinematics + dynamics update from measured state.
     *
     * @param q   joint positions   (size == info_.dof)
     * @param v   joint velocities  (size == info_.dof)
     *
     * After this call:
     *   data().M   = inertia matrix (dof x dof)
     *   data().nle = nonlinear effects (dof)
     *   j_ee_      = 6 x dof Jacobian (LOCAL_WORLD_ALIGNED)
     *   dj_ee_     = 6 x dof Jacobian time derivative
     */
    void updateKinematicsAndDynamics(const vector_t& q, const vector_t& v);

    /** 6 x dof EE Jacobian (LOCAL_WORLD_ALIGNED), populated by update(). */
    const matrix_t& eeJacobian()     const { return j_ee_; }
    /** 6 x dof EE Jacobian time derivative. */
    const matrix_t& eeJacobianDot()  const { return dj_ee_; }

    /**
     * Sub-selected arm mass matrix (dof x dof), populated by updateKinematicsAndDynamics().
     * Use this instead of data().M when the URDF contains extra joints (e.g. gripper).
     */
    const matrix_t& armMassMatrix()      const { return M_arm_; }
    /**
     * Sub-selected arm nonlinear effects (dof), populated by updateKinematicsAndDynamics().
     * Use this instead of data().nle when the URDF contains extra joints (e.g. gripper).
     */
    const vector_t& armNonLinearEffects() const { return nle_arm_; }

    /** Current EE position (world frame). */
    Eigen::Vector3d eePosition() const;
    /** Current EE rotation matrix (world frame). */
    Eigen::Matrix3d eeRotation() const;
    /** Current EE linear velocity (LOCAL_WORLD_ALIGNED). */
    Eigen::Vector3d eeLinearVelocity() const;
    /** Current EE angular velocity (LOCAL_WORLD_ALIGNED). */
    Eigen::Vector3d eeAngularVelocity() const;

private:
    bool initialized_ = false;

    std::unique_ptr<pinocchio::Model> model_;
    std::unique_ptr<pinocchio::Data>  data_;

    ArmModelInfo info_;

    matrix_t j_ee_;   // 6 x dof
    matrix_t dj_ee_;  // 6 x dof

    // Sub-selected dynamics quantities in arm-joint space
    matrix_t M_arm_;   // dof x dof
    vector_t nle_arm_; // dof

    // Ordered joint IDs in the pinocchio model (maps arm joints to q/v indices)
    std::vector<pinocchio::JointIndex> joint_ids_;
    // Pre-computed idx_q and idx_v for each arm joint
    std::vector<int> arm_idx_q_;
    std::vector<int> arm_idx_v_;

    // Full-model configuration/velocity buffers (size == model_->nq / model_->nv)
    vector_t q_full_;
    vector_t v_full_;

    // Cache last v for velocity queries
    vector_t v_last_;
};

} // namespace ocs2_wbc_controller
