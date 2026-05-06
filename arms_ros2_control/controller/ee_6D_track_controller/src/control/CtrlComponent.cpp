#include "ee_6d_track_controller/control/CtrlComponent.h"

#include <algorithm>
#include <limits>

#include <urdf_parser/urdf_parser.h>

namespace ee_6d_track_controller
{
    CtrlComponent::CtrlComponent(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node) : node_(node)
    {
        latest_input_.target = 0;
        latest_input_.x = 0.0F;
        latest_input_.y = 0.0F;
        latest_input_.z = 0.0F;
        latest_input_.roll = 0.0F;
        latest_input_.pitch = 0.0F;
        latest_input_.yaw = 0.0F;
        latest_input_.hand_command = -1;
        target_pose_publisher_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
            target_pose_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        target_axes_publisher_ = node_->create_publisher<visualization_msgs::msg::Marker>(
            target_axes_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    }

    void CtrlComponent::setJointNames(const std::vector<std::string>& joint_names)
    {
        joint_names_ = joint_names;
    }

    void CtrlComponent::setupInputSubscription(const std::string& topic_name)
    {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
        qos.best_effort();
        control_input_subscription_ = node_->create_subscription<arms_ros2_control_msgs::msg::Inputs>(
            topic_name,
            qos,
            [this](const arms_ros2_control_msgs::msg::Inputs::SharedPtr msg)
            {
                std::lock_guard<std::mutex> lock(input_mutex_);
                latest_input_ = *msg;
            });
    }

    bool CtrlComponent::initializeFromRobotDescription(const std::string& robot_description,
                                                       const std::string& base_frame,
                                                       const std::string& ee_frame)
    {
        // 构建 Pinocchio 模型，后续 FK/Jacobian/IK 全部基于该模型
        base_frame_ = base_frame.empty() ? "world" : base_frame;
        use_model_base_frame_ = false;
        urdf::ModelInterfaceSharedPtr urdf_tree = urdf::parseURDF(robot_description);
        if (urdf_tree == nullptr)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to parse robot_description");
            return false;
        }

        try
        {
            pinocchio::urdf::buildModel(urdf_tree, model_);
            data_ = std::make_unique<pinocchio::Data>(model_);
            q_model_ = Eigen::VectorXd::Zero(model_.nq);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to build Pinocchio model: %s", e.what());
            return false;
        }

        std::string resolved_ee_frame = ee_frame;
        if (!model_.existFrame(resolved_ee_frame))
        {
            const std::vector<std::string> ee_candidates = {"ee_1", "gripperStator", "ee_link"};
            bool found_fallback = false;
            for (const auto& candidate : ee_candidates)
            {
                if (model_.existFrame(candidate))
                {
                    resolved_ee_frame = candidate;
                    found_fallback = true;
                    RCLCPP_WARN(node_->get_logger(),
                                "End-effector frame '%s' not found, fallback to '%s'",
                                ee_frame.c_str(), resolved_ee_frame.c_str());
                    break;
                }
            }
            if (!found_fallback)
            {
                RCLCPP_ERROR(node_->get_logger(), "Failed to find end-effector frame: %s", ee_frame.c_str());
                return false;
            }
        }

        if (base_frame_ == "world")
        {
            use_model_base_frame_ = false;
        }
        else if (!model_.existFrame(base_frame_))
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Base frame '%s' not found in URDF model, fallback to world frame",
                        base_frame_.c_str());
            base_frame_ = "world";
            use_model_base_frame_ = false;
        }
        else
        {
            base_frame_id_ = model_.getFrameId(base_frame_);
            use_model_base_frame_ = true;
        }

        ee_frame_id_ = model_.getFrameId(resolved_ee_frame);

        if (!initializeJointMapping(robot_description))
        {
            return false;
        }

        if (joint_names_.empty())
        {
            RCLCPP_ERROR(node_->get_logger(), "Joint list is empty");
            return false;
        }

        model_ready_ = true;
        target_initialized_ = false;
        return true;
    }

    bool CtrlComponent::extractXmlParamValue(const std::string& xml,
                                             const std::string& param_name,
                                             double& value)
    {
        const std::string open_tag = "<param name=\"" + param_name + "\">";
        const size_t value_start = xml.find(open_tag);
        if (value_start == std::string::npos)
        {
            return false;
        }

        const size_t content_start = value_start + open_tag.size();
        const size_t content_end = xml.find("</param>", content_start);
        if (content_end == std::string::npos)
        {
            return false;
        }

        try
        {
            value = std::stod(xml.substr(content_start, content_end - content_start));
            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    bool CtrlComponent::loadRos2ControlPositionLimits(const std::string& robot_description,
                                                      const std::string& joint_name,
                                                      double& lower_limit,
                                                      double& upper_limit) const
    {
        const std::string joint_tag = "<joint name=\"" + joint_name + "\"";
        size_t search_start = 0;

        auto extract_attribute = [](const std::string& xml,
                                    const std::string& attr_name,
                                    double& value) -> bool
        {
            const std::string token = attr_name + "=\"";
            const size_t attr_pos = xml.find(token);
            if (attr_pos == std::string::npos)
            {
                return false;
            }

            const size_t value_start = attr_pos + token.size();
            const size_t value_end = xml.find('"', value_start);
            if (value_end == std::string::npos)
            {
                return false;
            }

            try
            {
                value = std::stod(xml.substr(value_start, value_end - value_start));
                return true;
            }
            catch (const std::exception&)
            {
                return false;
            }
        };

        while (true)
        {
            const size_t ros2_control_start = robot_description.find("<ros2_control", search_start);
            if (ros2_control_start == std::string::npos)
            {
                return false;
            }

            const size_t ros2_control_end = robot_description.find("</ros2_control>", ros2_control_start);
            const size_t section_end = (ros2_control_end == std::string::npos) ? robot_description.size() : ros2_control_end;

            const size_t joint_pos = robot_description.find(joint_tag, ros2_control_start);
            if (joint_pos == std::string::npos || joint_pos >= section_end)
            {
                search_start = section_end;
                continue;
            }

            const size_t joint_end_pos = robot_description.find("</joint>", joint_pos);
            const size_t joint_end = (joint_end_pos == std::string::npos || joint_end_pos > section_end) ? section_end : joint_end_pos;

            const size_t command_interface_pos =
                robot_description.find("<command_interface name=\"position\"", joint_pos);
            if (command_interface_pos == std::string::npos || command_interface_pos >= joint_end)
            {
                search_start = joint_end;
                continue;
            }

            const size_t command_open_end = robot_description.find('>', command_interface_pos);
            if (command_open_end == std::string::npos || command_open_end >= joint_end)
            {
                return false;
            }

            const size_t command_close_pos =
                robot_description.find("</command_interface>", command_open_end);
            const size_t command_end =
                (command_close_pos == std::string::npos || command_close_pos > joint_end) ? joint_end : command_close_pos;
            const std::string command_xml =
                robot_description.substr(command_interface_pos, command_end - command_interface_pos);

            const bool has_lower =
                extractXmlParamValue(command_xml, "min", lower_limit) ||
                extract_attribute(command_xml, "min", lower_limit);
            const bool has_upper =
                extractXmlParamValue(command_xml, "max", upper_limit) ||
                extract_attribute(command_xml, "max", upper_limit);

            return has_lower && has_upper;
        }
    }

    bool CtrlComponent::ready() const
    {
        return model_ready_;
    }

    void CtrlComponent::updateParams()
    {
        linear_scale_ = node_->get_parameter("track6d.linear_scale").as_double();
        angular_scale_ = node_->get_parameter("track6d.angular_scale").as_double();
        use_local_frame_ = node_->get_parameter("track6d.use_local_frame").as_bool();
        target_id_ = node_->get_parameter("track6d.target_id").as_int();
        position_gain_ = node_->get_parameter("track6d.position_gain").as_double();
        orientation_gain_ = node_->get_parameter("track6d.orientation_gain").as_double();
        damping_ = node_->get_parameter("track6d.damping").as_double();
        max_delta_q_ = node_->get_parameter("track6d.max_delta_q").as_double();
        axis_length_ = node_->get_parameter("track6d.axis_length").as_double();
    }

    bool CtrlComponent::updateModelState(const std::vector<double>& joint_positions)
    {
        if (!model_ready_ || !data_)
        {
            return false;
        }
        if (joint_positions.size() != joint_names_.size())
        {
            return false;
        }

        q_model_.setZero();
        for (size_t i = 0; i < joint_names_.size(); ++i)
        {
            q_model_(q_indices_[i]) = joint_positions[i];
        }
        pinocchio::forwardKinematics(model_, *data_, q_model_);
        pinocchio::updateFramePlacements(model_, *data_);
        return true;
    }

    bool CtrlComponent::computeForwardKinematics(const std::vector<double>& joint_positions,
                                                 Eigen::Vector3d& position,
                                                 Eigen::Matrix3d& rotation)
    {
        if (!updateModelState(joint_positions))
        {
            return false;
        }

        const auto& pose = data_->oMf[ee_frame_id_];
        if (use_model_base_frame_)
        {
            const auto& base_pose = data_->oMf[base_frame_id_];
            const auto relative_pose = base_pose.actInv(pose);
            position = relative_pose.translation();
            rotation = relative_pose.rotation();
        }
        else
        {
            position = pose.translation();
            rotation = pose.rotation();
        }
        return true;
    }

    void CtrlComponent::resetTargetToCurrent(const std::vector<double>& joint_positions)
    {
        if (!model_ready_)
        {
            return;
        }
        Eigen::Vector3d current_position;
        Eigen::Matrix3d current_rotation;
        if (!computeForwardKinematics(joint_positions, current_position, current_rotation))
        {
            return;
        }

        target_position_ = current_position;
        target_orientation_ = Eigen::Quaterniond(current_rotation);
        target_orientation_.normalize();
        target_initialized_ = true;
        publishTargetVisualization();
    }

    void CtrlComponent::integrateTarget(double dt)
    {
        if (!target_initialized_ || dt <= 0.0)
        {
            return;
        }

        updateParams();

        arms_ros2_control_msgs::msg::Inputs input;
        {
            std::lock_guard<std::mutex> lock(input_mutex_);
            input = latest_input_;
        }

        if (target_id_ > 0 && input.target != target_id_)
        {
            return;
        }

        // 手柄输入解释为末端线速度/角速度增量
        Eigen::Vector3d linear(input.x, input.y, input.z);
        Eigen::Vector3d angular(input.roll, input.pitch, input.yaw);
        linear *= linear_scale_;
        angular *= angular_scale_;

        const Eigen::Matrix3d target_rot = target_orientation_.toRotationMatrix();
        if (use_local_frame_)
        {
            // 局部坐标控制：先转到世界系再积分
            linear = target_rot * linear;
            angular = target_rot * angular;
        }

        // 目标位姿按 dt 积分，形成连续轨迹
        target_position_ += linear * dt;

        const Eigen::Vector3d delta_rotvec = angular * dt;
        const double angle = delta_rotvec.norm();
        if (angle > 1e-12)
        {
            const Eigen::Vector3d axis = delta_rotvec / angle;
            const Eigen::Quaterniond delta_q(Eigen::AngleAxisd(angle, axis));
            target_orientation_ = delta_q * target_orientation_;
            target_orientation_.normalize();
        }
        publishTargetVisualization();
    }

    bool CtrlComponent::solveIkStep(const std::vector<double>& joint_positions, std::vector<double>& joint_command)
    {
        if (!model_ready_ || !data_)
        {
            return false;
        }

        const size_t n = joint_names_.size();
        if (joint_positions.size() != n || lower_limits_.size() != n || upper_limits_.size() != n)
        {
            return false;
        }

        if (!target_initialized_)
        {
            resetTargetToCurrent(joint_positions);
        }

        Eigen::Vector3d current_position;
        Eigen::Matrix3d current_rotation;
        if (!computeForwardKinematics(joint_positions, current_position, current_rotation))
        {
            return false;
        }

        // 计算当前目标 frame 的几何雅可比 J
        pinocchio::computeJointJacobians(model_, *data_, q_model_);
        Eigen::Matrix<double, 6, Eigen::Dynamic> full_jacobian(6, model_.nv);
        pinocchio::getFrameJacobian(
            model_, *data_, ee_frame_id_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, full_jacobian);

        Eigen::MatrixXd j(6, n);
        for (size_t i = 0; i < n; ++i)
        {
            j.col(i) = full_jacobian.col(v_indices_[i]);
        }

        Eigen::Vector3d position_error = target_position_ - current_position;
        const Eigen::Matrix3d target_rotation = target_orientation_.toRotationMatrix();
        Eigen::Vector3d orientation_error = 0.5 * (
            current_rotation.col(0).cross(target_rotation.col(0)) +
            current_rotation.col(1).cross(target_rotation.col(1)) +
            current_rotation.col(2).cross(target_rotation.col(2)));

        Eigen::Matrix<double, 6, 1> error;
        error.head<3>() = position_gain_ * position_error;
        error.tail<3>() = orientation_gain_ * orientation_error;

        // 阻尼最小二乘：dq = J^T (J J^T + λ²I)^(-1) e
        Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::VectorXd dq = j.transpose() * (j * j.transpose() + damping_ * damping_ * identity).ldlt().solve(error);

        const double dq_norm = dq.norm();
        if (dq_norm > max_delta_q_ && dq_norm > 1e-12)
        {
            // 单步关节增量限幅，抑制突发大动作
            dq *= (max_delta_q_ / dq_norm);
        }

        joint_command = joint_positions;
        for (size_t i = 0; i < n; ++i)
        {
            const double unclamped = joint_positions[i] + dq(i);
            joint_command[i] = std::clamp(unclamped, lower_limits_[i], upper_limits_[i]);
        }
        publishTargetVisualization();
        return true;
    }

    bool CtrlComponent::initializeJointMapping(const std::string& robot_description)
    {
        q_indices_.clear();
        v_indices_.clear();
        lower_limits_.clear();
        upper_limits_.clear();
        q_indices_.reserve(joint_names_.size());
        v_indices_.reserve(joint_names_.size());
        lower_limits_.reserve(joint_names_.size());
        upper_limits_.reserve(joint_names_.size());

        for (const auto& joint_name : joint_names_)
        {
            if (!model_.existJointName(joint_name))
            {
                RCLCPP_ERROR(node_->get_logger(), "Joint %s not found in Pinocchio model", joint_name.c_str());
                return false;
            }

            const auto joint_id = model_.getJointId(joint_name);
            const auto& joint_model = model_.joints[joint_id];
            if (joint_model.nq() != 1 || joint_model.nv() != 1)
            {
                RCLCPP_ERROR(node_->get_logger(), "Joint %s is not 1-DoF, unsupported in simplified tracker",
                             joint_name.c_str());
                return false;
            }

            const int idx_q = static_cast<int>(joint_model.idx_q());
            const int idx_v = static_cast<int>(joint_model.idx_v());
            q_indices_.push_back(idx_q);
            v_indices_.push_back(idx_v);

            double lower_limit = 0.0;
            double upper_limit = 0.0;
            if (!loadRos2ControlPositionLimits(robot_description, joint_name, lower_limit, upper_limit))
            {
                RCLCPP_ERROR(node_->get_logger(),
                             "Failed to load ros2_control position limits for joint %s",
                             joint_name.c_str());
                return false;
            }

            lower_limits_.push_back(lower_limit);
            upper_limits_.push_back(upper_limit);
        }
        return true;
    }

    void CtrlComponent::publishTargetVisualization()
    {
        if (!target_initialized_ || base_frame_.empty())
        {
            return;
        }

        const rclcpp::Time now = node_->now();

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = now;
        pose_msg.header.frame_id = base_frame_;
        pose_msg.pose.position.x = target_position_.x();
        pose_msg.pose.position.y = target_position_.y();
        pose_msg.pose.position.z = target_position_.z();
        pose_msg.pose.orientation.w = target_orientation_.w();
        pose_msg.pose.orientation.x = target_orientation_.x();
        pose_msg.pose.orientation.y = target_orientation_.y();
        pose_msg.pose.orientation.z = target_orientation_.z();
        target_pose_publisher_->publish(pose_msg);

        visualization_msgs::msg::Marker marker_msg;
        marker_msg.header.stamp = now;
        marker_msg.header.frame_id = base_frame_;
        marker_msg.ns = "ee_6d_track_controller";
        marker_msg.id = 0;
        marker_msg.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker_msg.action = visualization_msgs::msg::Marker::ADD;
        marker_msg.pose.orientation.w = 1.0;
        marker_msg.scale.x = axis_length_ * 0.08;

        geometry_msgs::msg::Point p0;
        p0.x = target_position_.x();
        p0.y = target_position_.y();
        p0.z = target_position_.z();

        const Eigen::Matrix3d r = target_orientation_.toRotationMatrix();
        const Eigen::Vector3d px = target_position_ + r.col(0) * axis_length_;
        const Eigen::Vector3d py = target_position_ + r.col(1) * axis_length_;
        const Eigen::Vector3d pz = target_position_ + r.col(2) * axis_length_;

        geometry_msgs::msg::Point p1;
        p1.x = px.x();
        p1.y = px.y();
        p1.z = px.z();
        geometry_msgs::msg::Point p2;
        p2.x = py.x();
        p2.y = py.y();
        p2.z = py.z();
        geometry_msgs::msg::Point p3;
        p3.x = pz.x();
        p3.y = pz.y();
        p3.z = pz.z();

        marker_msg.points = {p0, p1, p0, p2, p0, p3};

        std_msgs::msg::ColorRGBA cx;
        cx.r = 1.0F;
        cx.g = 0.0F;
        cx.b = 0.0F;
        cx.a = 1.0F;
        std_msgs::msg::ColorRGBA cy;
        cy.r = 0.0F;
        cy.g = 1.0F;
        cy.b = 0.0F;
        cy.a = 1.0F;
        std_msgs::msg::ColorRGBA cz;
        cz.r = 0.0F;
        cz.g = 0.5F;
        cz.b = 1.0F;
        cz.a = 1.0F;
        marker_msg.colors = {cx, cx, cy, cy, cz, cz};
        target_axes_publisher_->publish(marker_msg);
    }
}
