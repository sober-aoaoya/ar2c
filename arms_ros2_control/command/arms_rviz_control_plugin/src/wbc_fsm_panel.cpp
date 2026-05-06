#include "arms_rviz_control_plugin/wbc_fsm_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <QTimer>

namespace arms_rviz_control_plugin
{

WbcFSMPanel::WbcFSMPanel(QWidget* parent)
    : rviz_common::Panel(parent)
{
    // ---- FSM state buttons ----
    btn_home_  = std::make_unique<QPushButton>("HOME");
    btn_hold_  = std::make_unique<QPushButton>("HOLD");
    btn_work_  = std::make_unique<QPushButton>("WORK");
    btn_wbc_   = std::make_unique<QPushButton>("WBC");

    btn_home_->setMinimumHeight(36);
    btn_hold_->setMinimumHeight(36);
    btn_work_->setMinimumHeight(36);
    btn_wbc_->setMinimumHeight(36);

    // ---- Force task buttons ----
    btn_force_on_  = std::make_unique<QPushButton>("EE Force ON");
    btn_force_off_ = std::make_unique<QPushButton>("EE Force OFF");
    btn_force_on_->setMinimumHeight(32);
    btn_force_off_->setMinimumHeight(32);

    // Highlight WBC button
    btn_wbc_->setStyleSheet(
        "QPushButton { background-color: #3a7fc1; color: white; font-weight: bold; border-radius: 4px; }"
        "QPushButton:hover { background-color: #2e66a3; }");
    btn_force_on_->setStyleSheet(
        "QPushButton { background-color: #2e8b57; color: white; border-radius: 4px; }"
        "QPushButton:hover { background-color: #236b43; }");
    btn_force_off_->setStyleSheet(
        "QPushButton { background-color: #c0392b; color: white; border-radius: 4px; }"
        "QPushButton:hover { background-color: #922b21; }");

    // ---- State label ----
    label_state_ = std::make_unique<QLabel>("Current State: HOLD");
    label_state_->setAlignment(Qt::AlignCenter);

    // ---- Layout ----
    auto* fsm_box = new QGroupBox("FSM State");
    auto* fsm_layout = new QHBoxLayout;
    fsm_layout->addWidget(btn_home_.get());
    fsm_layout->addWidget(btn_hold_.get());
    fsm_layout->addWidget(btn_work_.get());
    fsm_layout->addWidget(btn_wbc_.get());
    fsm_box->setLayout(fsm_layout);

    auto* force_box = new QGroupBox("EE Force Control");
    auto* force_layout = new QHBoxLayout;
    force_layout->addWidget(btn_force_on_.get());
    force_layout->addWidget(btn_force_off_.get());
    force_box->setLayout(force_layout);

    auto* main_layout = new QVBoxLayout;
    main_layout->addWidget(label_state_.get());
    main_layout->addWidget(fsm_box);
    main_layout->addWidget(force_box);
    setLayout(main_layout);

    // ---- Connections ----
    connect(btn_home_.get(),      &QPushButton::clicked, this, &WbcFSMPanel::onToHome);
    connect(btn_hold_.get(),      &QPushButton::clicked, this, &WbcFSMPanel::onToHold);
    connect(btn_work_.get(),      &QPushButton::clicked, this, &WbcFSMPanel::onToWork);
    connect(btn_wbc_.get(),       &QPushButton::clicked, this, &WbcFSMPanel::onToWBC);
    connect(btn_force_on_.get(),  &QPushButton::clicked, this, &WbcFSMPanel::onForceOn);
    connect(btn_force_off_.get(), &QPushButton::clicked, this, &WbcFSMPanel::onForceOff);
}

WbcFSMPanel::~WbcFSMPanel() = default;

void WbcFSMPanel::onInitialize()
{
    // Use RViz's existing node (same executor, same spin loop) – matching Ee6DFSMPanel approach
    node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

    fsm_pub_ = node_->create_publisher<std_msgs::msg::Int32>("/fsm_command", 10);
    fsm_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
        "/fsm_command", 10,
        [this](const std_msgs::msg::Int32::SharedPtr msg)
        {
            onFsmCommandReceived(msg);
        });
}

void WbcFSMPanel::onFsmCommandReceived(const std_msgs::msg::Int32::SharedPtr msg)
{
    switch (msg->data)
    {
    case 100: setCurrentState("HOME");  break;
    case 101: setCurrentState("HOLD");  break;
    case 102: setCurrentState("WORK");  break;
    case 103: setCurrentState("WBC");   break;
    case 104: setCurrentState("WBC [Force ON]");  break;
    case 105: setCurrentState("WBC [Force OFF]"); break;
    default: break;
    }
    last_cmd_ = msg->data;
}

void WbcFSMPanel::setCurrentState(const std::string& state)
{
    current_state_ = state;
    label_state_->setText(QString::fromStdString("Current State: " + state));
}

void WbcFSMPanel::publishCommand(int32_t command)
{
    if (!node_) return;
    std_msgs::msg::Int32 msg;
    msg.data = command;
    fsm_pub_->publish(msg);
}

void WbcFSMPanel::onToHome()  { publishCommand(100); }
void WbcFSMPanel::onToHold()  { publishCommand(101); }
void WbcFSMPanel::onToWork()  { publishCommand(102); }
void WbcFSMPanel::onToWBC()   { publishCommand(103); }
void WbcFSMPanel::onForceOn() { publishCommand(104); }
void WbcFSMPanel::onForceOff(){ publishCommand(105); }

void WbcFSMPanel::load(const rviz_common::Config& /*config*/) {}
void WbcFSMPanel::save(rviz_common::Config /*config*/) const {}

} // namespace arms_rviz_control_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(arms_rviz_control_plugin::WbcFSMPanel, rviz_common::Panel)
