#ifndef YLR1D_HMI__PANELS__DECISION_PANEL_HPP_
#define YLR1D_HMI__PANELS__DECISION_PANEL_HPP_

// 决策层 HMI 面板（2026-08-21，决策层 v3）：
//   1. 任务下拉框选任务（底座相对移动 / 机械臂末端相对移动）；
//   2. 参数表单随任务动态显示（底座 dx/dy/dtheta；臂 part/dx/dy/dz/droll/dpitch/dyaw）；
//   3. 「发送任务」-> /decision/mission（Mission action）→ 顶层 mission_server；
//   4. 控制过程可观：goal 状态 / phase / progress / 执行时长 / /decision/status / /decision/health；
//   5. 「取消任务」-> 取消在途 mission（传播到中层 halt BT -> 下层取消 plan 层 action）。
// 定位：HMI 管控制（指令 / 时间 / 执行过程）；系统稳定性由 rviz DecisionStatusPanel 管。

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <ylr1d_decision/action/mission.hpp>

#include <QWidget>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QComboBox>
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

class DecisionPanel : public QWidget {
  Q_OBJECT
public:
  explicit DecisionPanel(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void onTaskChanged(int index);
  void onSend();
  void onCancel();
  void refresh();

private:
  void updateParamForm();
  void appendLog(const std::string & msg);
  void updateStatusText();

  rclcpp::Node::SharedPtr node_;
  using Mission = ylr1d_decision::action::Mission;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Mission>;
  rclcpp_action::Client<Mission>::SharedPtr mission_client_;
  GoalHandle::SharedPtr active_goal_;

  // UI
  QComboBox * task_combo_;
  QLineEdit * param_edits_[7];   // 最多 7 参数（臂）
  QLabel * param_labels_[7];
  int param_count_{3};           // 当前任务参数个数（底座 3 / 臂 7）
  QPushButton * send_btn_;
  QPushButton * cancel_btn_;
  QLabel * state_label_;
  QLabel * health_label_;
  QPlainTextEdit * cmd_log_;

  // 状态
  std::string goal_state_str_{"idle"};
  std::string health_str_{"-"};
  std::string last_phase_{"-"};
  std::string last_task_{"-"};
  std::chrono::steady_clock::time_point t0_{};
  std::chrono::steady_clock::time_point goal_start_{};
  bool goal_active_{false};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr health_sub_;
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__DECISION_PANEL_HPP_