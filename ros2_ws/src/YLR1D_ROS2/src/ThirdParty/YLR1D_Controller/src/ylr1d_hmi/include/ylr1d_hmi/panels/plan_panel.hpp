#ifndef YLR1D_HMI__PANELS__PLAN_PANEL_HPP_
#define YLR1D_HMI__PANELS__PLAN_PANEL_HPP_

/// 规划层 HMI 面板（模拟决策层下发导航指令，规划层 P2，2026-08-16）。
///
/// 功能：
///   1. 下发 NavigateToPose：输入目标 map 坐标 x / y / yaw + 「发送导航」；
///   2. 取消当前导航（「取消导航」）；
///   3. 控制过程可观：goal 状态、当前目标指令（x/y/yaw）、执行时长、
///      机器人 map 位姿（/amcl_pose）、nav2 输出（/cmd_vel + 运动箭头）。
///
/// 依赖：nav2_msgs（NavigateToPose）、geometry_msgs（PoseWithCovarianceStamped）、
///       geometry_msgs（Twist）。Qt5 Widgets + rclcpp 结合方式同 monitor_panel。

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include "ylr1d_hmi/panels/chassis_direction_widget.hpp"

#include <QWidget>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QString>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QPlainTextEdit>

#include <memory>
#include <string>
#include <chrono>

namespace ylr1d_hmi {

/// 规划 HMI 面板（决策层下发导航 + 状态监视）
class PlanPanel : public QWidget {
  Q_OBJECT
public:
  explicit PlanPanel(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void onSendGoal();
  void onCancelGoal();
  void refresh();

private:
  void updateStatusText();

  rclcpp::Node::SharedPtr node_;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandle::SharedPtr active_goal_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

  // 状态（订阅回调更新）
  std::string amcl_pose_str_{"-"};
  std::string cmd_vel_str_{"-"};
  std::string goal_state_str_{"idle"};
  std::string goal_state_detail_{""};

  // UI
  QLineEdit * x_edit_;
  QLineEdit * y_edit_;
  QLineEdit * yaw_edit_;
  QPushButton * send_btn_;
  QPushButton * cancel_btn_;
  QLabel * goal_state_label_;
  QLabel * pose_label_;
  QLabel * cmd_vel_label_;
  QLabel * hint_label_;
  QLabel * goal_detail_label_;                        // 控制指令详情 + 执行时长
  ChassisDirectionWidget * ch_dir_widget_{nullptr};   // 运动可视化（nav2 cmd_vel）
  QPlainTextEdit * cmd_log_{nullptr};                 // 指令下发记录（只显示，不落盘）
  int last_mode_{-1};                                 // 底盘 mode 变化追踪（-1=初始）

  // 控制指令 + 时间（控制过程可观）
  std::chrono::steady_clock::time_point t0_{};          // 运行基准（构造时刻）
  std::chrono::steady_clock::time_point goal_start_{};  // goal 开始时刻
  bool goal_active_{false};                             // 是否有活动 goal
  double goal_x_{0.0}, goal_y_{0.0}, goal_yaw_{0.0};    // 当前目标（map 系）

  void appendLog(const std::string & msg);             // 追加指令下发记录
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__PLAN_PANEL_HPP_