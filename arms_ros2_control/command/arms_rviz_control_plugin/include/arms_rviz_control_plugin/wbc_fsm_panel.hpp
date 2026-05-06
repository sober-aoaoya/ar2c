#pragma once

#include <memory>
#include <string>

#include <QWidget>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

namespace arms_rviz_control_plugin
{

/**
 * WBCFSMPanel – RViz2 panel for controlling ocs2_wbc_controller FSM.
 *
 * FSM command mapping (switch_command_base = 100):
 *   100 → HOME
 *   101 → HOLD
 *   102 → WORK
 *   103 → WBC
 *   104 → EE Force ON
 *   105 → EE Force OFF
 */
class WbcFSMPanel : public rviz_common::Panel
{
    Q_OBJECT

public:
  explicit WbcFSMPanel(QWidget* parent = nullptr);
  ~WbcFSMPanel() override;

    void onInitialize() override;
    void load(const rviz_common::Config& config) override;
    void save(rviz_common::Config config) const override;

private Q_SLOTS:
    void onToHome();
    void onToHold();
    void onToWork();
    void onToWBC();
    void onForceOn();
    void onForceOff();

private:
    void publishCommand(int32_t command);
    void setCurrentState(const std::string& state);
    void onFsmCommandReceived(const std_msgs::msg::Int32::SharedPtr msg);

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr   fsm_pub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fsm_sub_;

    std::unique_ptr<QPushButton> btn_home_;
    std::unique_ptr<QPushButton> btn_hold_;
    std::unique_ptr<QPushButton> btn_work_;
    std::unique_ptr<QPushButton> btn_wbc_;
    std::unique_ptr<QPushButton> btn_force_on_;
    std::unique_ptr<QPushButton> btn_force_off_;
    std::unique_ptr<QLabel>      label_state_;

    int32_t     last_cmd_    = 0;
    std::string current_state_ = "HOLD";
};

} // namespace arms_rviz_control_plugin
