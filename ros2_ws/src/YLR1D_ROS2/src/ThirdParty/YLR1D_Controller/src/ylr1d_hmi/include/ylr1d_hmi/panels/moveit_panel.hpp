#ifndef YLR1D_HMI__PANELS__MOVEIT_PANEL_HPP_
#define YLR1D_HMI__PANELS__MOVEIT_PANEL_HPP_

/// 规划层机械臂 HMI 面板（模拟决策层下发 MoveIt 规划指令，规划层 P4，2026-08-17；
/// 2026-08-20 改为 action 客户端 /plan/moveit/moveit_move——topic 接口 action 化）。
///
/// 功能（与 PlanPanel 对称；hmi 管控制——指令/时间/执行过程）：
///   1. 组合目标：part（0=躯干 1=左臂 2=右臂）+ 位姿 x/y/z/qx/qy/qz/qw
///      （统一 Link_Base 系；part=0 时 x/y/z 为**瞄准目标点**，姿态由躯干瞄准
///      解算器生成，q 输入忽略）+ 夹爪模式（-1 不动 / 0 张开 / 1 闭合）
///      + "仅夹爪"勾选（不发臂段，只动夹爪）→ 发 /plan/moveit/moveit_move action；
///   2. 取消：取消当前目标（action cancel → 服务器发布 control cancel → bridge 中止）；
///   3. 执行状态：当前末端位姿（实时 TF 查询，part=0 → Link_GlobalCameraSensor）
///      + 目标状态（ACCEPTED/EXECUTING/SUCCEEDED/ABORTED/REJECTED/CANCELED）
///      + 指令下发记录（QPlainTextEdit 只读 + 时间戳 [xx.xs]）；
///   4. 切换 part 时把输入框填充为该 part 当前末端位姿（TF），便于微调。
///   注：独立夹爪按钮已删（2026-08-20）——夹爪并入 action 的 gripper_mode；
///   底层 /plan/moveit/gripper_goal topic 仍保留供决策层编排用。

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <ylr1d_plan_moveit/action/move_it_move.hpp>

#include <QWidget>
#include <QLabel>
#include <QLineEdit>
#include <QComboBox>
#include <QCheckBox>
#include <QPushButton>
#include <QTimer>
#include <QPlainTextEdit>

#include <memory>
#include <string>
#include <chrono>

namespace ylr1d_hmi {

class MoveitPanel : public QWidget {
  Q_OBJECT
public:
  explicit MoveitPanel(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void onSendGoal();                 // 组合目标 → /plan/moveit/moveit_move action
  void onCancel();                   // 取消当前目标
  void onPartChanged();              // part 切换：输入框填充当前末端位姿
  void refresh();

private:
  using MoveItMove = ylr1d_plan_moveit::action::MoveItMove;
  using GoalHandle = rclcpp_action::ClientGoalHandle<MoveItMove>;

  int8_t currentPart() const;                          // 0=躯干 1=左臂 2=右臂
  geometry_msgs::msg::PoseStamped currentPose() const; // 从输入框构建（frame=Link_Base）
  // 查询 part 末端当前位姿（TF；成功返回 true 并填充 out，frame=Link_Base）
  bool queryCurrentPose(int8_t part, geometry_msgs::msg::PoseStamped & out) const;
  void sendGoal(const std::shared_ptr<MoveItMove::Goal> & goal);
  void onGoalResponse(const GoalHandle::SharedPtr & gh);
  void onFeedback(const GoalHandle::SharedPtr & gh,
                  const std::shared_ptr<const MoveItMove::Feedback> & fb);
  void onResult(const GoalHandle::WrappedResult & res);
  void setStatus(const std::string & text);
  void setResult(const std::string & text);
  void appendLog(const std::string & msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<MoveItMove>::SharedPtr action_client_;
  GoalHandle::SharedPtr active_goal_;   // 当前目标（cancel 用；完成/取消后置空）

  // TF（当前末端位姿查询）
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // UI：组合目标（part + 位姿 + 夹爪模式 + 仅夹爪）
  QComboBox * arm_part_combo_;
  QLineEdit * x_edit_;
  QLineEdit * y_edit_;
  QLineEdit * z_edit_;
  QLineEdit * qx_edit_;
  QLineEdit * qy_edit_;
  QLineEdit * qz_edit_;
  QLineEdit * qw_edit_;
  QComboBox * gripper_mode_combo_;   // -1 不动 / 0 张开 / 1 闭合
  QCheckBox * only_gripper_check_;   // 仅夹爪（不发臂段）
  QPushButton * send_btn_;
  QPushButton * cancel_btn_;
  // UI：执行状态 + 指令记录
  QLabel * exec_state_label_;
  QPlainTextEdit * cmd_log_;
  // UI：当前末端位姿（实时，TF 查询）+ 目标结果（action）
  QLabel * cur_pose_label_;
  QLabel * result_label_;

  std::chrono::steady_clock::time_point t0_{};  // 运行基准（构造时刻）
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__MOVEIT_PANEL_HPP_