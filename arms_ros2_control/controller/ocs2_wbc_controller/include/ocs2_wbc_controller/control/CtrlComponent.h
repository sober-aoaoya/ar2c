#pragma once

#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <atomic>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/time.hpp>

#include <ocs2_wbc_controller/control/WbcParams.h>
#include <ocs2_wbc_controller/interface/ArmModelAdapter.h>
#include <ocs2_wbc_controller/wbc/WBCArm.h>
#include <ocs2_wbc_controller/wbc/DynamicsProjection.h>
#include <ocs2_wbc_controller/utils/SafetyChecker.h>

namespace ocs2_wbc_controller
{

/**
 * Central WBC controller component.
 *
 * Responsibilities:
 *   - Hold ArmModelAdapter (Pinocchio model)
 *   - Hold WBCArm (main QP solver)
 *   - Hold DynamicsProjection (prior QP, optional)
 *   - Subscribe to EE pose / twist / wrench commands
 *   - Expose runWbc() called by StateWBC each cycle
 */
class CtrlComponent
{
public:
    explicit CtrlComponent(std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node);

    /**
     * Initialize from robot_description URDF string.
     * Called when /robot_description topic is received.
     */
    void initializeFromRobotDescription(const std::string& urdf,
                                        const std::string& base_frame,
                                        const std::string& ee_frame,
                                        const std::vector<std::string>& joint_names);

    /** Load WBC config from ROS parameters on the node. */
    void loadParams();

    /** Subscribe to EE command topics. */
    void setupSubscriptions();

    bool ready() const { return initialized_; }

    /**
     * Run one WBC step.
     *
     * @param q          current joint positions   [n]
     * @param dq         current joint velocities  [n]
     * @param dt         control period (s)
     * @param ddq_out    output joint accelerations [n]
     * @param tau_out    output joint torques       [n]
     * @return true if QP succeeded
     */
    bool runWbc(const std::vector<double>& q,
                const std::vector<double>& dq,
                double dt,
                std::vector<double>& ddq_out,
                std::vector<double>& tau_out);

    /** Called from StateWBC::enter() – lock desired state to current. */
    void resetTargetToCurrent(const std::vector<double>& q_current);

    /**
     * Called from StateWBC every cycle after integrating WBC output.
     * Feeds the newly integrated q/dq back so the joint-PD task stays consistent.
     */
    void updateJointDesired(const std::vector<double>& q_des,
                            const std::vector<double>& dq_des);

    void enableForceTask(bool enable);
    bool isForceTaskEnabled() const;

    const ArmModelAdapter& adapter() const { return *adapter_; }

private:
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;

    std::unique_ptr<ArmModelAdapter>      adapter_;
    std::unique_ptr<WBCArm>               wbc_arm_;
    std::unique_ptr<DynamicsProjection>   dyn_proj_;
    std::unique_ptr<SafetyChecker>        safety_;

    ArmModelInfo   model_info_;
    WbcConfig      config_;

    std::atomic<bool> initialized_{false};
    std::mutex        mutex_;

    // EE command caches (locked by mutex_)
    // p_target_ / R_target_: the "true" goal set by pose cmd or accumulated by twist.
    // p_des_   / R_des_    : what the WBC actually sees; approaches the target at a
    //                         limited speed each cycle (approachTarget), so large
    //                         pose-command jumps are filtered into smooth motion.
    vector3_t    p_target_;
    quaternion_t R_target_{quaternion_t::Identity()};
    vector3_t    p_des_;
    quaternion_t R_des_{quaternion_t::Identity()};
    vector3_t    v_des_lin_{vector3_t::Zero()};
    vector3_t    v_des_ang_{vector3_t::Zero()};
    rclcpp::Time twist_cmd_time_{0, 0, RCL_ROS_TIME};  // last twist stamp
    vector6_t    wrench_des_{vector6_t::Zero()};
    vector6_t    wrench_meas_{vector6_t::Zero()};

    // Approach speed limits (loaded from params, see wbc.target.approach_*)
    double approach_lin_speed_{0.15};  // m/s
    double approach_ang_speed_{0.8};   // rad/s

    // Joint desired, updated each cycle from StateWBC
    vector_t    q_des_internal_;
    vector_t    dq_des_internal_;

    // Integrate twist velocity into p_target_/R_target_ each cycle
    void integrateTwistTarget(double dt);

    // Move p_des_/R_des_ toward p_target_/R_target_ at limited speed.
    // Called every cycle regardless of command mode.
    void approachTarget(double dt);

    // ROS subscriptions
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr   ee_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr  ee_twist_sub_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr ee_wrench_cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr ee_wrench_state_sub_;

    // Publish current EE target for RViz visualization
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ee_target_pub_;

    void onEEPoseCmd(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void onEETwistCmd(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void onEEWrenchCmd(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
    void onEEWrenchState(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
};

} // namespace ocs2_wbc_controller
