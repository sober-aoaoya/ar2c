#include "ocs2_wbc_controller/interface/ArmModelAdapter.h"

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/model.hpp>

#include <stdexcept>
#include <sstream>

namespace ocs2_wbc_controller
{

void ArmModelAdapter::initializeFromUrdf(const std::string& urdf_string,
                                          const std::string& base_frame,
                                          const std::string& ee_frame,
                                          const std::vector<std::string>& joint_names)
{
    // Build model from URDF (fixed-base: no free-flyer joint)
    model_ = std::make_unique<pinocchio::Model>();
    pinocchio::urdf::buildModelFromXML(urdf_string, *model_);
    data_ = std::make_unique<pinocchio::Data>(*model_);

    info_.base_frame = base_frame;
    info_.ee_frame   = ee_frame;
    info_.dof        = joint_names.size();

    // Locate EE frame
    if (!model_->existFrame(ee_frame))
    {
        std::ostringstream oss;
        oss << "[ArmModelAdapter] EE frame '" << ee_frame << "' not found in URDF.";
        throw std::runtime_error(oss.str());
    }
    info_.ee_frame_id = static_cast<size_t>(model_->getFrameId(ee_frame));

    // Collect joint indices and limits (in the order of joint_names)
    joint_ids_.clear();
    info_.torque_limits = vector_t(info_.dof);
    info_.joint_lower   = vector_t(info_.dof);
    info_.joint_upper   = vector_t(info_.dof);

    arm_idx_q_.clear();
    arm_idx_v_.clear();

    for (size_t i = 0; i < info_.dof; ++i)
    {
        const auto& jname = joint_names[i];
        if (!model_->existJointName(jname))
        {
            std::ostringstream oss;
            oss << "[ArmModelAdapter] Joint '" << jname << "' not found in URDF.";
            throw std::runtime_error(oss.str());
        }
        pinocchio::JointIndex jid = model_->getJointId(jname);
        joint_ids_.push_back(jid);

        int idx_q = model_->joints[jid].idx_q();
        int idx_v = model_->joints[jid].idx_v();
        arm_idx_q_.push_back(idx_q);
        arm_idx_v_.push_back(idx_v);

        info_.joint_lower(i)   = model_->lowerPositionLimit(idx_q);
        info_.joint_upper(i)   = model_->upperPositionLimit(idx_q);
        info_.torque_limits(i) = model_->effortLimit(idx_v);
    }

    // Initialize full-model buffers (model_->nq may be > dof when URDF has extra joints)
    q_full_ = pinocchio::neutral(*model_);  // default neutral (zeros for revolute, etc.)
    v_full_ = vector_t::Zero(model_->nv);

    j_ee_    = matrix_t::Zero(6, info_.dof);
    dj_ee_   = matrix_t::Zero(6, info_.dof);
    M_arm_   = matrix_t::Zero(info_.dof, info_.dof);
    nle_arm_ = vector_t::Zero(info_.dof);
    v_last_  = vector_t::Zero(info_.dof);

    initialized_ = true;
}

void ArmModelAdapter::updateKinematicsAndDynamics(const vector_t& q, const vector_t& v)
{
    if (!initialized_) return;

    const size_t n = info_.dof;

    // Map arm joint positions/velocities into full-model buffers.
    // q_full_ starts at the neutral configuration (handles non-arm joints safely).
    // This is necessary when the URDF contains extra joints (e.g. gripper) so that
    // model_->nq > dof.
    for (size_t i = 0; i < n; ++i)
    {
        q_full_(arm_idx_q_[i]) = q(i);
        v_full_(arm_idx_v_[i]) = v(i);
    }

    pinocchio::forwardKinematics(*model_, *data_, q_full_, v_full_);
    pinocchio::computeJointJacobians(*model_, *data_);
    pinocchio::updateFramePlacements(*model_, *data_);
    pinocchio::crba(*model_, *data_, q_full_);
    data_->M.triangularView<Eigen::StrictlyLower>() =
        data_->M.transpose().triangularView<Eigen::StrictlyLower>();
    pinocchio::nonLinearEffects(*model_, *data_, q_full_, v_full_);
    pinocchio::computeJointJacobiansTimeVariation(*model_, *data_, q_full_, v_full_);

    // Extract EE Jacobian columns for arm joints only
    pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(info_.ee_frame_id);
    matrix_t J_full  = matrix_t::Zero(6, model_->nv);
    matrix_t dJ_full = matrix_t::Zero(6, model_->nv);
    pinocchio::getFrameJacobian(*model_, *data_, fid,
                                pinocchio::LOCAL_WORLD_ALIGNED, J_full);
    pinocchio::getFrameJacobianTimeVariation(*model_, *data_, fid,
                                             pinocchio::LOCAL_WORLD_ALIGNED, dJ_full);

    for (size_t i = 0; i < n; ++i)
    {
        j_ee_.col(i)  = J_full.col(arm_idx_v_[i]);
        dj_ee_.col(i) = dJ_full.col(arm_idx_v_[i]);
    }

    // Sub-select arm-joint mass matrix and nonlinear effects
    for (size_t i = 0; i < n; ++i)
    {
        nle_arm_(i) = data_->nle(arm_idx_v_[i]);
        for (size_t j = 0; j < n; ++j)
            M_arm_(i, j) = data_->M(arm_idx_v_[i], arm_idx_v_[j]);
    }

    v_last_ = v;
}

Eigen::Vector3d ArmModelAdapter::eePosition() const
{
    pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(info_.ee_frame_id);
    return data_->oMf[fid].translation();
}

Eigen::Matrix3d ArmModelAdapter::eeRotation() const
{
    pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(info_.ee_frame_id);
    return data_->oMf[fid].rotation();
}

Eigen::Vector3d ArmModelAdapter::eeLinearVelocity() const
{
    if (!initialized_) return Eigen::Vector3d::Zero();
    pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(info_.ee_frame_id);
    auto vel = pinocchio::getFrameVelocity(*model_, *data_, fid,
                                           pinocchio::LOCAL_WORLD_ALIGNED);
    return vel.linear();
}

Eigen::Vector3d ArmModelAdapter::eeAngularVelocity() const
{
    if (!initialized_) return Eigen::Vector3d::Zero();
    pinocchio::FrameIndex fid = static_cast<pinocchio::FrameIndex>(info_.ee_frame_id);
    auto vel = pinocchio::getFrameVelocity(*model_, *data_, fid,
                                           pinocchio::LOCAL_WORLD_ALIGNED);
    return vel.angular();
}

} // namespace ocs2_wbc_controller
