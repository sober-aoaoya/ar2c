#include "arms_rviz_control_plugin/ocs2_fsm_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QHBoxLayout>
#include <memory>
#include <functional>

namespace arms_rviz_control_plugin
{
    OCS2FSMPanel::OCS2FSMPanel(QWidget* parent)
        : Panel(parent)
    {
        auto* main_layout = new QVBoxLayout(this);

        auto* title_layout = new QHBoxLayout();
        auto* title_label = new QLabel("Current FSM", this);
        title_label->setStyleSheet("QLabel { font-weight: bold; font-size: 14px; }");
        current_state_label_ = std::make_unique<QLabel>("HOLD", this);
        current_state_label_->setStyleSheet(
            "QLabel { padding: 1px 4px; background-color: #e3f2fd; border: 1px solid #2196F3; "
            "font-weight: bold; font-size: 9px; border-radius: 2px; margin: 0px; }");
        current_state_label_->setFixedHeight(16);
        current_state_label_->setAlignment(Qt::AlignCenter);
        title_layout->addStretch();
        title_layout->addWidget(title_label);
        title_layout->addWidget(current_state_label_.get());
        title_layout->addStretch();
        main_layout->addLayout(title_layout);

        auto* button_group = new QGroupBox(this);
        auto* button_layout = new QVBoxLayout(button_group);
        button_layout->setSpacing(2);

        to_home_btn_ = std::make_unique<QPushButton>("HOME", this);
        to_home_btn_->setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; }");
        button_layout->addWidget(to_home_btn_.get());

        to_hold_btn_ = std::make_unique<QPushButton>("HOLD", this);
        to_hold_btn_->setStyleSheet("QPushButton { background-color: #FF9800; color: white; font-weight: bold; }");
        button_layout->addWidget(to_hold_btn_.get());

        to_movej_btn_ = std::make_unique<QPushButton>("MOVEJ", this);
        to_movej_btn_->setStyleSheet("QPushButton { background-color: #009688; color: white; font-weight: bold; }");
        button_layout->addWidget(to_movej_btn_.get());

        to_ocs2_btn_ = std::make_unique<QPushButton>("OCS2", this);
        to_ocs2_btn_->setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; }");
        button_layout->addWidget(to_ocs2_btn_.get());

        main_layout->addWidget(button_group);

        connect(to_home_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onToHome);
        connect(to_hold_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onToHold);
        connect(to_movej_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onToMoveJ);
        connect(to_ocs2_btn_.get(), &QPushButton::clicked, this, &OCS2FSMPanel::onToOCS2);

        updateButtonVisibility();
    }

    OCS2FSMPanel::~OCS2FSMPanel() = default;

    void OCS2FSMPanel::onInitialize()
    {
        node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

        fsm_command_publisher_ = node_->create_publisher<std_msgs::msg::Int32>(
            "/fsm_command", 10);

        fsm_command_subscriber_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/fsm_command", 10,
            std::bind(&OCS2FSMPanel::onFsmCommandReceived, this, std::placeholders::_1));

        RCLCPP_INFO(node_->get_logger(), "FSM Panel initialized with /fsm_command topic");
    }

    void OCS2FSMPanel::onToHome()
    {
        publishCommand(1);
        setCurrentState("HOME");
    }

    void OCS2FSMPanel::onToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void OCS2FSMPanel::onToMoveJ()
    {
        publishCommand(4);
        setCurrentState("MOVEJ");
    }

    void OCS2FSMPanel::onToOCS2()
    {
        publishCommand(3);
        setCurrentState("OCS2");
    }

    void OCS2FSMPanel::publishCommand(int32_t command)
    {
        auto msg = std_msgs::msg::Int32();
        msg.data = command;

        fsm_command_publisher_->publish(msg);
        current_command_ = command;

        RCLCPP_INFO(node_->get_logger(), "Published FSM command: %d", command);
    }

    void OCS2FSMPanel::updateStatusDisplay()
    {
        updateButtonVisibility();
    }

    void OCS2FSMPanel::updateButtonVisibility()
    {
        if (current_state_ == "HOME")
        {
            to_home_btn_->setVisible(false);
            to_hold_btn_->setVisible(true);
            to_movej_btn_->setVisible(true);
            to_ocs2_btn_->setVisible(false);
        }
        else if (current_state_ == "HOLD")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(false);
            to_movej_btn_->setVisible(true);
            to_ocs2_btn_->setVisible(false);
        }
        else if (current_state_ == "MOVEJ")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(true);
            to_movej_btn_->setVisible(false);
            to_ocs2_btn_->setVisible(true);
        }
        else if (current_state_ == "OCS2")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(true);
            to_movej_btn_->setVisible(true);
            to_ocs2_btn_->setVisible(false);
        }
        else
        {
            to_home_btn_->setVisible(false);
            to_hold_btn_->setVisible(false);
            to_movej_btn_->setVisible(false);
            to_ocs2_btn_->setVisible(false);
        }
    }

    void OCS2FSMPanel::setCurrentState(const std::string& state)
    {
        current_state_ = state;
        current_state_label_->setText(QString::fromStdString(state));
        updateButtonVisibility();
    }

    void OCS2FSMPanel::load(const rviz_common::Config& config)
    {
        Panel::load(config);
    }

    void OCS2FSMPanel::save(rviz_common::Config config) const
    {
        Panel::save(config);
    }

    void OCS2FSMPanel::onFsmCommandReceived(const std_msgs::msg::Int32::SharedPtr msg)
    {
        // OCS2 panel transitions: HOME/HOLD/MOVEJ/OCS2
        std::string new_state = current_state_;
        const int32_t command = msg->data;
        bool valid_transition = false;
        switch (command)
        {
        case 1:
            if (current_state_ == "HOLD" || current_state_ == "MOVEJ" || current_state_ == "OCS2")
            {
                new_state = "HOME";
                valid_transition = true;
            }
            break;
        case 2:
            if (current_state_ == "HOME" || current_state_ == "MOVEJ" || current_state_ == "OCS2")
            {
                new_state = "HOLD";
                valid_transition = true;
            }
            break;
        case 3:
            if (current_state_ == "MOVEJ")
            {
                new_state = "OCS2";
                valid_transition = true;
            }
            break;
        case 4:
            if (current_state_ == "HOME" || current_state_ == "HOLD" || current_state_ == "OCS2")
            {
                new_state = "MOVEJ";
                valid_transition = true;
            }
            break;
        default:
            break;
        }

        if (valid_transition)
        {
            setCurrentState(new_state);
            current_command_ = command;
        }
    }
} // namespace arms_rviz_control_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::OCS2FSMPanel, rviz_common::Panel)
