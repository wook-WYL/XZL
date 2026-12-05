#ifndef YLR1D_HMI__PANELS__MOVEIT_STATUS_WIDGET_HPP_
#define YLR1D_HMI__PANELS__MOVEIT_STATUS_WIDGET_HPP_

// 机械臂规划系统状态 Widget（规划层 P4，2026-08-17）——展示 moveit 规划层相关
// 节点的"基本状况"（在线 + 关键话题新鲜度），供 rviz 面板（MoveitStatusPanel）使用。
// 与 NavStatusWidget 对称，遵循 rviz2 管系统稳定性的职责划分。
//
// 展示内容：
//   1. move_group 本体：move_group（MoveIt 逆解 + 运动规划，服务端）节点在线；
//   2. plan 层指令转换：moveit_bridge（MoveIt 规划 → 转译层 ArmMove/GripperMove）在线；
//   3. 规划接口话题新鲜度：/plan/moveit/{moveit_goal,gripper_goal}。
//
// 判定：节点在线 = get_node_names()（2s 轮询）含该节点名；数据新鲜度 = TopicStatus。

#include <rclcpp/rclcpp.hpp>
#include <ylr1d_plan_moveit/msg/move_it_goal.hpp>
#include <ylr1d_plan_moveit/msg/gripper_goal.hpp>

#include <QWidget>
#include <QLabel>
#include <QTimer>

#include <memory>
#include <set>
#include <string>

#include "ylr1d_hmi/common/topic_status.hpp"

namespace ylr1d_hmi {

class MoveitStatusWidget : public QWidget {
  Q_OBJECT
public:
  explicit MoveitStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void refresh();

private:
  void updateLabels();
  static QString nodeLine(const std::string & name, const std::set<std::string> & online);
  static QString dataText(const TopicStatus & s, double stale_thresh);

  rclcpp::Node::SharedPtr node_;
  QTimer * timer_;

  QLabel * move_group_label_;  // move_group 本体
  QLabel * bridge_label_;      // plan 层指令转换（moveit_bridge）
  QLabel * topic_label_;       // 规划接口话题新鲜度

  TopicStatus moveit_goal_status_;    // /plan/moveit/moveit_goal
  TopicStatus gripper_goal_status_;   // /plan/moveit/gripper_goal

  rclcpp::Subscription<ylr1d_plan_moveit::msg::MoveItGoal>::SharedPtr moveit_goal_sub_;
  rclcpp::Subscription<ylr1d_plan_moveit::msg::GripperGoal>::SharedPtr gripper_goal_sub_;
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__MOVEIT_STATUS_WIDGET_HPP_