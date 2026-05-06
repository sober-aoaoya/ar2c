#include "ocs2_wbc_controller/control/CtrlComponent.h"

#include <Eigen/Geometry>
#include <pinocchio/spatial/explog.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ocs2_wbc_controller
{

CtrlComponent::CtrlComponent(std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node)
    : node_(std::move(node))
    , p_des_(vector3_t::Zero())
{}

// ---------------------------------------------------------------------------
// Initialization
// ---------------------------------------------------------------------------
void CtrlComponent::loadParams()
{
    auto& n = *node_;

    config_.enable_dynamics_projection =
        n.get_parameter("wbc.enable_dynamics_projection").as_bool();
    config_.enable_force_task =
        n.get_parameter("wbc.enable_force_task").as_bool();
    config_.use_wrench_feedback =
        n.get_parameter("wbc.use_wrench_feedback").as_bool();

    config_.qp.max_iteration          = (int)n.get_parameter("wbc.qp.max_iteration").as_int();
    config_.qp.hessian_regularization = n.get_parameter("wbc.qp.hessian_regularization").as_double();
    config_.qp.constraint_tolerance   = n.get_parameter("wbc.qp.constraint_tolerance").as_double();

    auto& g = config_.gains;
    g.ee_pos_kp    = n.get_parameter("wbc.gain.ee_pos_kp").as_double();
    g.ee_pos_kd    = n.get_parameter("wbc.gain.ee_pos_kd").as_double();
    g.ee_ori_kp    = n.get_parameter("wbc.gain.ee_ori_kp").as_double();
    g.ee_ori_kd    = n.get_parameter("wbc.gain.ee_ori_kd").as_double();
    g.ee_force_kp  = n.get_parameter("wbc.gain.ee_force_kp").as_double();
    g.ee_torque_kp = n.get_parameter("wbc.gain.ee_torque_kp").as_double();

    auto kp_vec = n.get_parameter("wbc.gain.joint_pd_kp_per_joint").as_double_array();
    auto kd_vec = n.get_parameter("wbc.gain.joint_pd_kd_per_joint").as_double_array();
    if (kp_vec.empty())
        kp_vec.push_back(n.get_parameter("wbc.gain.joint_pd_kp").as_double());
    if (kd_vec.empty())
        kd_vec.push_back(n.get_parameter("wbc.gain.joint_pd_kd").as_double());

    g.kp_joint = Eigen::Map<vector_t>(kp_vec.data(), kp_vec.size());
    g.kd_joint = Eigen::Map<vector_t>(kd_vec.data(), kd_vec.size());

    auto& w = config_.weights;
    w.ee_pose   = n.get_parameter("wbc.weight.ee_pose").as_double();
    w.ee_ori    = n.get_parameter("wbc.weight.ee_ori").as_double();
    w.ee_twist  = n.get_parameter("wbc.weight.ee_twist").as_double();
    w.ee_wrench = n.get_parameter("wbc.weight.ee_wrench").as_double();
    w.joint_pd  = n.get_parameter("wbc.weight.joint_pd").as_double();
    w.prior     = n.get_parameter("wbc.weight.prior").as_double();
    w.ddq_reg   = n.get_parameter("wbc.weight.ddq_reg").as_double();
    w.tau_reg   = n.get_parameter("wbc.weight.tau_reg").as_double();
    w.fc_reg    = n.get_parameter("wbc.weight.fc_reg").as_double();

    auto& l = config_.limits;
    l.ddq    = n.get_parameter("wbc.limit.ddq").as_double();
    l.tau    = n.get_parameter("wbc.limit.tau").as_double();
    l.force  = n.get_parameter("wbc.limit.force").as_double();
    l.torque = n.get_parameter("wbc.limit.torque").as_double();

    approach_lin_speed_ = n.get_parameter("wbc.target.approach_lin_speed").as_double();
    approach_ang_speed_ = n.get_parameter("wbc.target.approach_ang_speed").as_double();
}

void CtrlComponent::initializeFromRobotDescription(const std::string& urdf,
                                                    const std::string& base_frame,
                                                    const std::string& ee_frame,
                                                    const std::vector<std::string>& joint_names)
{
    if (initialized_) return;
    std::lock_guard<std::mutex> lock(mutex_);

    try
    {
        adapter_ = std::make_unique<ArmModelAdapter>();
        adapter_->initializeFromUrdf(urdf, base_frame, ee_frame, joint_names);
        model_info_ = adapter_->info();

        const size_t n = model_info_.dof;
        q_des_internal_  = vector_t::Zero(n);
        dq_des_internal_ = vector_t::Zero(n);

        wbc_arm_ = std::make_unique<WBCArm>(*adapter_, model_info_, config_);
        wbc_arm_->enableForceTask(config_.enable_force_task);

        if (config_.enable_dynamics_projection)
            dyn_proj_ = std::make_unique<DynamicsProjection>(*adapter_, model_info_, config_);

        safety_ = std::make_unique<SafetyChecker>(config_.limits);

        initialized_ = true;
        RCLCPP_INFO(node_->get_logger(),
                    "[CtrlComponent] Initialized: dof=%zu, ee_frame='%s'",
                    n, ee_frame.c_str());
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(node_->get_logger(),
                     "[CtrlComponent] Initialization failed: %s", e.what());
    }
}

// ---------------------------------------------------------------------------
// Subscriptions & publisher
// ---------------------------------------------------------------------------
void CtrlComponent::setupSubscriptions()
{
    auto& n = *node_;

    const std::string pose_topic   = n.get_parameter("wbc.topic.ee_pose_cmd").as_string();
    const std::string twist_topic  = n.get_parameter("wbc.topic.ee_twist_cmd").as_string();
    const std::string wrench_topic = n.get_parameter("wbc.topic.ee_wrench_cmd").as_string();
    const std::string state_topic  = n.get_parameter("wbc.topic.ee_wrench_state").as_string();
    const std::string target_topic = n.get_parameter("wbc.topic.ee_target_pose").as_string();

    ee_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { onEEPoseCmd(msg); });

    ee_twist_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        twist_topic, 10,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { onEETwistCmd(msg); });

    ee_wrench_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
        wrench_topic, 10,
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) { onEEWrenchCmd(msg); });

    ee_wrench_state_sub_ = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
        state_topic, 10,
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) { onEEWrenchState(msg); });

    ee_target_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(target_topic, 10);
}

// ---------------------------------------------------------------------------
// Target management
// ---------------------------------------------------------------------------
void CtrlComponent::resetTargetToCurrent(const std::vector<double>& q_current)
{
    if (!initialized_) return;
    std::lock_guard<std::mutex> lock(mutex_);

    const size_t n = model_info_.dof;
    if (q_current.size() >= n)
    {
        for (size_t i = 0; i < n; ++i)
            q_des_internal_(i) = q_current[i];
    }
    dq_des_internal_.setZero();

    // FK to compute current EE pose → lock it as the target
    if (adapter_ && adapter_->isInitialized())
    {
        adapter_->updateKinematicsAndDynamics(q_des_internal_, dq_des_internal_);
        p_des_    = adapter_->eePosition();
        R_des_    = Eigen::Quaterniond(adapter_->eeRotation());
        // Sync the "true goal" so approachTarget sees zero initial error
        p_target_ = p_des_;
        R_target_  = R_des_;
    }
    v_des_lin_.setZero();
    v_des_ang_.setZero();
    twist_cmd_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void CtrlComponent::updateJointDesired(const std::vector<double>& q_des,
                                       const std::vector<double>& dq_des)
{
    // Called from StateWBC after integrating WBC ddq output.
    // No lock needed – called from the real-time update() thread only.
    const size_t n = model_info_.dof;
    const size_t sz = std::min(n, q_des.size());
    for (size_t i = 0; i < sz; ++i)
    {
        q_des_internal_(i)  = q_des[i];
        dq_des_internal_(i) = dq_des[i];
    }
}

// ---------------------------------------------------------------------------
// Integrate twist velocity into EE target pose (padp-style continuous update)
// ---------------------------------------------------------------------------
void CtrlComponent::integrateTwistTarget(double dt)
{
    // Timeout: if the last twist command is older than twist_cmd_timeout, zero out
    const double timeout =
        node_->get_parameter("wbc.target.twist_cmd_timeout").as_double();

    const rclcpp::Time now = node_->get_clock()->now();
    const double age = (twist_cmd_time_.nanoseconds() == 0)
                       ? std::numeric_limits<double>::infinity()
                       : (now - twist_cmd_time_).seconds();

    if (age > timeout)
    {
        v_des_lin_.setZero();
        v_des_ang_.setZero();
        return;
    }

    if (v_des_lin_.norm() < 1e-6 && v_des_ang_.norm() < 1e-6) return;

    // Integrate linear velocity into the *goal* (p_target_), not directly into
    // p_des_.  approachTarget() will then move p_des_ toward p_target_ at a
    // limited rate each cycle.  For typical slow twist commands the step is
    // smaller than the approach budget, so p_des_ tracks p_target_ with no lag.
    p_target_ += v_des_lin_ * dt;

    // Integrate angular velocity into R_target_ using Rodrigues formula
    const double omega_norm = v_des_ang_.norm() * dt;
    if (omega_norm > 1e-8)
    {
        Eigen::AngleAxisd aa(omega_norm, v_des_ang_.normalized());
        R_target_ = Eigen::Quaterniond(aa) * R_target_;
        R_target_.normalize();
    }
}

// ---------------------------------------------------------------------------
// approachTarget – move p_des_/R_des_ toward p_target_/R_target_ each cycle
// ---------------------------------------------------------------------------
void CtrlComponent::approachTarget(double dt)
{
    // --- linear position ---
    const double lin_budget = approach_lin_speed_ * dt;
    const Eigen::Vector3d dp = p_target_ - p_des_;
    const double dp_norm = dp.norm();
    if (dp_norm > lin_budget)
        p_des_ += dp * (lin_budget / dp_norm);
    else
        p_des_ = p_target_;

    // --- orientation (slerp with angle-rate limit) ---
    const double ang_budget = approach_ang_speed_ * dt;
    // Error quaternion: R_target_ * R_des_^{-1}
    const Eigen::Quaterniond q_err = R_target_ * R_des_.conjugate();
    // Use AngleAxis to get the rotation magnitude
    Eigen::AngleAxisd aa(q_err);
    double angle = aa.angle();
    // Normalise angle into [0, π]
    if (angle > M_PI) angle = 2.0 * M_PI - angle;
    if (angle > 1e-6)
    {
        const double t = std::min(1.0, ang_budget / angle);
        R_des_ = R_des_.slerp(t, R_target_);
        R_des_.normalize();
    }
    else
    {
        R_des_ = R_target_;
    }
}

// ---------------------------------------------------------------------------
// runWbc
// ---------------------------------------------------------------------------
bool CtrlComponent::runWbc(const std::vector<double>& q,
                            const std::vector<double>& dq,
                            double dt,
                            std::vector<double>& ddq_out,
                            std::vector<double>& tau_out)
{
    if (!initialized_) return false;
    std::lock_guard<std::mutex> lock(mutex_);

    const size_t n = model_info_.dof;

    // --- Step 1: integrate twist velocity into p_target_/R_target_ (padp-style) ---
    if (node_->get_parameter("wbc.target.enable_internal_twist_integration").as_bool())
        integrateTwistTarget(dt);

    // --- Step 2: move p_des_/R_des_ toward p_target_/R_target_ at limited rate ---
    // This converts any large pose-command jump into a smooth velocity-limited
    // approach, identical in effect to padp's updateManipulationEECommand and
    // ee_6D_track_controller's integrateTarget + max_delta_q clamping.
    approachTarget(dt);

    // Build rbdStateMeasured = [q(n), dq(n)]
    vector_t rbd(2 * n);
    for (size_t i = 0; i < n; ++i)
    {
        rbd(i)     = q[i];
        rbd(n + i) = dq[i];
    }

    // --- Update WBCArm targets (mirror of padp setEndEffectorCommand / setEndEffectorWrench) ---
    wbc_arm_->setEEPoseCommand(p_des_, R_des_);
    wbc_arm_->setEETwistCommand(v_des_lin_, v_des_ang_);
    wbc_arm_->setEEWrenchCommand(wrench_des_);
    wbc_arm_->setMeasuredWrench(wrench_meas_);
    wbc_arm_->setJointDesired(q_des_internal_, dq_des_internal_);

    // --- Optional: dynamics-projection prior (mirror of padp setPrior) ---
    if (config_.enable_dynamics_projection && dyn_proj_)
    {
        dyn_proj_->setJointDesired(q_des_internal_, dq_des_internal_);
        vector_t prior = dyn_proj_->computePrior(rbd, dt);
        wbc_arm_->setPrior(prior);
    }

    // --- Solve main WBC QP ---
    vector_t result;
    bool ok = wbc_arm_->solve(rbd, dt, result);

    if (!ok)
    {
        // QP infeasible or failed: fall back to gravity compensation so the
        // arm holds its current position instead of collapsing under gravity.
        // ddq = 0, tau = nle (nonlinear effects ≈ gravity + Coriolis).
        const vector_t& nle = adapter_->armNonLinearEffects();
        result.setZero();
        result.segment(n + 6, n) = nle;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[CtrlComponent] QP failed – using gravity compensation fallback.");
    }

    if (safety_) safety_->clamp(result, n);

    ddq_out.resize(n);
    tau_out.resize(n);
    for (size_t i = 0; i < n; ++i)
    {
        ddq_out[i] = result(i);
        tau_out[i] = result(n + 6 + i);
    }

    // --- Log EE target vs actual + per-joint WBC output (2 Hz) ---
    {
        const vector3_t p_meas = adapter_->eePosition();
        const Eigen::Quaterniond q_meas(adapter_->eeRotation());
        const Eigen::Matrix3d R_err = R_des_.toRotationMatrix() * adapter_->eeRotation().transpose();
        const vector3_t ori_err = pinocchio::log3(R_err);
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
            "[WBC] pos_des=(%.3f, %.3f, %.3f)  pos_meas=(%.3f, %.3f, %.3f)  "
            "pos_err=%.4f m | "
            "ori_des=(w=%.3f,x=%.3f,y=%.3f,z=%.3f)  "
            "ori_meas=(w=%.3f,x=%.3f,y=%.3f,z=%.3f)  ori_err=%.4f rad",
            p_des_.x(), p_des_.y(), p_des_.z(),
            p_meas.x(), p_meas.y(), p_meas.z(),
            (p_des_ - p_meas).norm(),
            R_des_.w(), R_des_.x(), R_des_.y(), R_des_.z(),
            q_meas.w(), q_meas.x(), q_meas.y(), q_meas.z(),
            ori_err.norm());

        if (!ddq_out.empty() && !tau_out.empty())
        {
            // Show per-joint WBC accelerations and feedforward torques
            std::string ddq_str, tau_str;
            for (size_t i = 0; i < ddq_out.size(); ++i)
            {
                char buf[32];
                std::snprintf(buf, sizeof(buf), " %.2f", ddq_out[i]);
                ddq_str += buf;
                std::snprintf(buf, sizeof(buf), " %.2f", tau_out[i]);
                tau_str += buf;
            }
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
                "[WBC] ddq_out=[%s]  tau_ff=[%s]",
                ddq_str.c_str(), tau_str.c_str());
        }
    }

    // --- Publish current EE target for RViz ---
    if (ee_target_pub_)
    {
        geometry_msgs::msg::PoseStamped target_msg;
        target_msg.header.stamp    = node_->get_clock()->now();
        target_msg.header.frame_id = model_info_.base_frame;
        target_msg.pose.position.x = p_des_.x();
        target_msg.pose.position.y = p_des_.y();
        target_msg.pose.position.z = p_des_.z();
        target_msg.pose.orientation.w = R_des_.w();
        target_msg.pose.orientation.x = R_des_.x();
        target_msg.pose.orientation.y = R_des_.y();
        target_msg.pose.orientation.z = R_des_.z();
        ee_target_pub_->publish(target_msg);
    }

    return ok;
}

// ---------------------------------------------------------------------------
// Force task control
// ---------------------------------------------------------------------------
void CtrlComponent::enableForceTask(bool enable)
{
    if (wbc_arm_) wbc_arm_->enableForceTask(enable);
}

bool CtrlComponent::isForceTaskEnabled() const
{
    return wbc_arm_ ? wbc_arm_->isForceTaskEnabled() : false;
}

// ---------------------------------------------------------------------------
// Topic callbacks
// ---------------------------------------------------------------------------
void CtrlComponent::onEEPoseCmd(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    // Store the desired goal in p_target_/R_target_.  The WBC working target
    // (p_des_/R_des_) will approach this at a limited rate each cycle via
    // approachTarget(), preventing large instantaneous errors in the QP.
    p_target_ = vector3_t(msg->pose.position.x,
                          msg->pose.position.y,
                          msg->pose.position.z);
    R_target_ = Eigen::Quaterniond(msg->pose.orientation.w,
                                   msg->pose.orientation.x,
                                   msg->pose.orientation.y,
                                   msg->pose.orientation.z);
    R_target_.normalize();

    // Zero velocity feedforward on fresh pose command (matches padp convention)
    if (node_->get_parameter("wbc.target.zero_twist_on_pose_cmd").as_bool())
    {
        v_des_lin_.setZero();
        v_des_ang_.setZero();
        twist_cmd_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
}

void CtrlComponent::onEETwistCmd(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    v_des_lin_ = vector3_t(msg->twist.linear.x,
                           msg->twist.linear.y,
                           msg->twist.linear.z);
    v_des_ang_ = vector3_t(msg->twist.angular.x,
                           msg->twist.angular.y,
                           msg->twist.angular.z);
    twist_cmd_time_ = rclcpp::Time(msg->header.stamp);
}

void CtrlComponent::onEEWrenchCmd(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    wrench_des_(0) = msg->wrench.force.x;
    wrench_des_(1) = msg->wrench.force.y;
    wrench_des_(2) = msg->wrench.force.z;
    wrench_des_(3) = msg->wrench.torque.x;
    wrench_des_(4) = msg->wrench.torque.y;
    wrench_des_(5) = msg->wrench.torque.z;
}

void CtrlComponent::onEEWrenchState(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    wrench_meas_(0) = msg->wrench.force.x;
    wrench_meas_(1) = msg->wrench.force.y;
    wrench_meas_(2) = msg->wrench.force.z;
    wrench_meas_(3) = msg->wrench.torque.x;
    wrench_meas_(4) = msg->wrench.torque.y;
    wrench_meas_(5) = msg->wrench.torque.z;
}

} // namespace ocs2_wbc_controller
