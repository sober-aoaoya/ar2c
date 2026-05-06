#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#pragma GCC diagnostic pop

#include <arms_ros2_control_msgs/msg/inputs.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace ee_6d_track_controller
{
    class CtrlComponent
    {
    public:
        explicit CtrlComponent(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node);

        void setJointNames(const std::vector<std::string>& joint_names);
        void setupInputSubscription(const std::string& topic_name);
        bool initializeFromRobotDescription(const std::string& robot_description,
                                            const std::string& base_frame,
                                            const std::string& ee_frame);
        bool ready() const;

        void resetTargetToCurrent(const std::vector<double>& joint_positions);
        void integrateTarget(double dt);
        bool solveIkStep(const std::vector<double>& joint_positions, std::vector<double>& joint_command);

    private:
        bool updateModelState(const std::vector<double>& joint_positions);
        bool computeForwardKinematics(const std::vector<double>& joint_positions,
                                      Eigen::Vector3d& position,
                                      Eigen::Matrix3d& rotation);
        void updateParams();
        bool initializeJointMapping(const std::string& robot_description);
        bool loadRos2ControlPositionLimits(const std::string& robot_description,
                                           const std::string& joint_name,
                                           double& lower_limit,
                                           double& upper_limit) const;
        static bool extractXmlParamValue(const std::string& xml,
                                         const std::string& param_name,
                                         double& value);
        void publishTargetVisualization();

        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
        std::vector<std::string> joint_names_;
        rclcpp::Subscription<arms_ros2_control_msgs::msg::Inputs>::SharedPtr control_input_subscription_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_axes_publisher_;
        std::string base_frame_;

        mutable std::mutex input_mutex_;
        arms_ros2_control_msgs::msg::Inputs latest_input_;

        pinocchio::Model model_;
        std::unique_ptr<pinocchio::Data> data_;
        pinocchio::FrameIndex ee_frame_id_{0};
        pinocchio::FrameIndex base_frame_id_{0};
        bool use_model_base_frame_{false};
        Eigen::VectorXd q_model_;
        std::vector<int> q_indices_;
        std::vector<int> v_indices_;
        std::vector<double> lower_limits_;
        std::vector<double> upper_limits_;
        bool model_ready_{false};
        bool target_initialized_{false};

        Eigen::Vector3d target_position_{Eigen::Vector3d::Zero()};
        Eigen::Quaterniond target_orientation_{Eigen::Quaterniond::Identity()};

        double linear_scale_{0.2};
        double angular_scale_{1.0};
        double position_gain_{2.0};
        double orientation_gain_{2.0};
        double damping_{0.01};
        double max_delta_q_{0.08};
        bool use_local_frame_{true};
        int target_id_{1};
        double axis_length_{0.08};
        std::string target_pose_topic_{"/left_current_target"};
        std::string target_axes_topic_{"/visualization_marker"};
    };
}
