#pragma once

#include <string>
#include <vector>
#include <ocs2_wbc_controller/wbc/Task.h>

namespace ocs2_wbc_controller
{

/**
 * Arm model structural information (replaces CentroidalModelInfo for fixed-base arms).
 */
struct ArmModelInfo
{
    size_t dof          = 6;   // number of arm joints (6 for Z1)
    size_t ee_frame_id  = 0;   // Pinocchio frame index for the end-effector
    std::string base_frame = "world";
    std::string ee_frame   = "link06";

    // Per-joint torque limits (size == dof), loaded from URDF or yaml
    vector_t torque_limits;
    // Per-joint position limits
    vector_t joint_lower;
    vector_t joint_upper;
};

/**
 * Runtime gains and weights loaded from ros2 parameters.
 */
struct WbcGains
{
    // Joint PD regularization
    vector_t kp_joint;     // per-joint; fallback to scalar kp if size != dof
    vector_t kd_joint;

    // EE position / orientation PD
    double ee_pos_kp  = 10.0;
    double ee_pos_kd  = 4.0;
    double ee_ori_kp  = 2.0;
    double ee_ori_kd  = 1.0;

    // EE force / torque proportional (feedback when wrench sensor available)
    double ee_force_kp  = 0.2;
    double ee_torque_kp = 0.1;
};

struct WbcWeights
{
    // Position and orientation can be weighted independently so that a
    // loosely-tracked / infeasible orientation target does not interfere
    // with position convergence.  ee_pose is the position (linear) weight;
    // ee_ori is the orientation (angular) weight.
    double ee_pose    = 10.0;   // EE position (linear) tracking weight
    double ee_ori     =  2.0;   // EE orientation (angular) tracking weight
    double ee_twist   =  2.0;
    double ee_wrench  =  1.0;
    double joint_pd   =  2.0;
    double prior      =  1.0;
    double ddq_reg    = 5e-3;
    double tau_reg    = 5e-4;
    double fc_reg     = 2e-3;
};

struct WbcLimits
{
    double ddq    = 20.0;
    double tau    = 60.0;
    double force  = 50.0;
    double torque = 2.0;
};

struct WbcQpOptions
{
    int    max_iteration          = 100;
    double hessian_regularization = 1e-6;
    double constraint_tolerance   = 1e-6;
};

/**
 * Complete WBC configuration aggregated from yaml parameters.
 */
struct WbcConfig
{
    bool   enable_dynamics_projection = true;
    bool   enable_force_task          = false;
    bool   use_wrench_feedback        = false;

    WbcGains    gains;
    WbcWeights  weights;
    WbcLimits   limits;
    WbcQpOptions qp;
};

} // namespace ocs2_wbc_controller
