#include "arms_rviz_control_plugin/ee6d_fsm_panel.hpp"

#include <functional>
#include <memory>
#include <QHBoxLayout>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>

namespace arms_rviz_control_plugin
{
    Ee6DFSMPanel::Ee6DFSMPanel(QWidget* parent)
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

        to_work_btn_ = std::make_unique<QPushButton>("WORK", this);
        to_work_btn_->setStyleSheet("QPushButton { background-color: #009688; color: white; font-weight: bold; }");
        button_layout->addWidget(to_work_btn_.get());

        to_track6d_btn_ = std::make_unique<QPushButton>("6D TRACK", this);
        to_track6d_btn_->setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; }");
        button_layout->addWidget(to_track6d_btn_.get());

        main_layout->addWidget(button_group);

        connect(to_home_btn_.get(), &QPushButton::clicked, this, &Ee6DFSMPanel::onToHome);
        connect(to_hold_btn_.get(), &QPushButton::clicked, this, &Ee6DFSMPanel::onToHold);
        connect(to_work_btn_.get(), &QPushButton::clicked, this, &Ee6DFSMPanel::onToWork);
        connect(to_track6d_btn_.get(), &QPushButton::clicked, this, &Ee6DFSMPanel::onToTrack6D);

        updateButtonVisibility();
    }

    Ee6DFSMPanel::~Ee6DFSMPanel() = default;

    void Ee6DFSMPanel::onInitialize()
    {
        node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

        fsm_command_publisher_ = node_->create_publisher<std_msgs::msg::Int32>("/fsm_command", 10);
        fsm_command_subscriber_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/fsm_command", 10,
            std::bind(&Ee6DFSMPanel::onFsmCommandReceived, this, std::placeholders::_1));

        RCLCPP_INFO(node_->get_logger(), "Ee6D FSM Panel initialized with /fsm_command topic");
    }

    void Ee6DFSMPanel::onToHome()
    {
        publishCommand(1);
        setCurrentState("HOME");
    }

    void Ee6DFSMPanel::onToHold()
    {
        publishCommand(2);
        setCurrentState("HOLD");
    }

    void Ee6DFSMPanel::onToWork()
    {
        publishCommand(4);
        setCurrentState("WORK");
    }

    void Ee6DFSMPanel::onToTrack6D()
    {
        publishCommand(3);
        setCurrentState("TRACK6D");
    }

    void Ee6DFSMPanel::publishCommand(int32_t command)
    {
        auto msg = std_msgs::msg::Int32();
        msg.data = command;
        fsm_command_publisher_->publish(msg);
        current_command_ = command;
        RCLCPP_INFO(node_->get_logger(), "Published FSM command: %d", command);
    }

    void Ee6DFSMPanel::updateButtonVisibility()
    {
        if (current_state_ == "HOME")
        {
            to_home_btn_->setVisible(false);
            to_hold_btn_->setVisible(true);
            to_work_btn_->setVisible(true);
            to_track6d_btn_->setVisible(false);
        }
        else if (current_state_ == "HOLD")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(false);
            to_work_btn_->setVisible(true);
            to_track6d_btn_->setVisible(false);
        }
        else if (current_state_ == "WORK")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(true);
            to_work_btn_->setVisible(false);
            to_track6d_btn_->setVisible(true);
        }
        else if (current_state_ == "TRACK6D")
        {
            to_home_btn_->setVisible(true);
            to_hold_btn_->setVisible(true);
            to_work_btn_->setVisible(true);
            to_track6d_btn_->setVisible(false);
        }
        else
        {
            to_home_btn_->setVisible(false);
            to_hold_btn_->setVisible(false);
            to_work_btn_->setVisible(false);
            to_track6d_btn_->setVisible(false);
        }
    }

    void Ee6DFSMPanel::setCurrentState(const std::string& state)
    {
        current_state_ = state;
        current_state_label_->setText(QString::fromStdString(state));
        updateButtonVisibility();
    }

    void Ee6DFSMPanel::load(const rviz_common::Config& config)
    {
        Panel::load(config);
    }

    void Ee6DFSMPanel::save(rviz_common::Config config) const
    {
        Panel::save(config);
    }

    void Ee6DFSMPanel::onFsmCommandReceived(const std_msgs::msg::Int32::SharedPtr msg)
    {
        // Ee6D panel transitions: HOME/HOLD/WORK/TRACK6D
        std::string new_state = current_state_;
        const int32_t command = msg->data;
        bool valid_transition = false;

        switch (command)
        {
        case 1:
            if (current_state_ == "HOLD" || current_state_ == "WORK" || current_state_ == "TRACK6D")
            {
                new_state = "HOME";
                valid_transition = true;
            }
            break;
        case 2:
            if (current_state_ == "HOME" || current_state_ == "WORK" || current_state_ == "TRACK6D")
            {
                new_state = "HOLD";
                valid_transition = true;
            }
            break;
        case 3:
            if (current_state_ == "WORK")
            {
                new_state = "TRACK6D";
                valid_transition = true;
            }
            break;
        case 4:
            if (current_state_ == "HOME" || current_state_ == "HOLD" || current_state_ == "TRACK6D")
            {
                new_state = "WORK";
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
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::Ee6DFSMPanel, rviz_common::Panel)
