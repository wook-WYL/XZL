// ylr1d_decision —— 下层 plan_client（规划层对接，v3）
//
// 定位：包装规划层两个 action client，为中层提供两个内部 action：
//   /decision/plan/navigate  -> /navigate_to_pose（nav2）
//   /decision/plan/moveit    -> /plan/moveit/moveit_move（moveit_goal_server）
// 只负责"准确发消息 + 收 result + 取消传播"，不做任何计算
// （相对增量 -> 绝对目标的换算在中层 BT 叶子节点完成）。

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <ylr1d_plan_moveit/action/move_it_move.hpp>

#include <ylr1d_decision/action/plan_navigate.hpp>
#include <ylr1d_decision/action/plan_move_it.hpp>

#include <memory>
#include <string>

namespace ylr1d_decision {

class PlanClient : public rclcpp::Node {
public:
  explicit PlanClient(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using PlanNavigate = ylr1d_decision::action::PlanNavigate;
  using PlanMoveIt = ylr1d_decision::action::PlanMoveIt;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using MoveItMove = ylr1d_plan_moveit::action::MoveItMove;

  using NavGh = rclcpp_action::ServerGoalHandle<PlanNavigate>;
  using MoveItGh = rclcpp_action::ServerGoalHandle<PlanMoveIt>;

  // ── 内部 action server（中层 → 下层）──
  rclcpp_action::Server<PlanNavigate>::SharedPtr nav_srv_;
  rclcpp_action::Server<PlanMoveIt>::SharedPtr moveit_srv_;

  // ── 规划层 action client ──
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<MoveItMove>::SharedPtr moveit_client_;

  // ── navigate 处理 ──
  rclcpp_action::GoalResponse navOnGoal(const rclcpp_action::GoalUUID &,
                                        std::shared_ptr<const PlanNavigate::Goal> goal);
  void navOnAccepted(std::shared_ptr<NavGh> gh);
  rclcpp_action::CancelResponse navOnCancel(std::shared_ptr<NavGh> gh);
  void finalizeNav(std::shared_ptr<NavGh> gh, rclcpp_action::ResultCode code,
                   const std::string & msg);

  // ── moveit 处理 ──
  rclcpp_action::GoalResponse moveitOnGoal(const rclcpp_action::GoalUUID &,
                                           std::shared_ptr<const PlanMoveIt::Goal> goal);
  void moveitOnAccepted(std::shared_ptr<MoveItGh> gh);
  rclcpp_action::CancelResponse moveitOnCancel(std::shared_ptr<MoveItGh> gh);
  void finalizeMoveIt(std::shared_ptr<MoveItGh> gh, rclcpp_action::ResultCode code,
                      const std::string & msg);

  // ── 看门狗 / 健康 ──
  void onWatchdog();
  void publishHealth();
  std::string healthState() const;

  // ── 成员 ──
  std::shared_ptr<NavGh> nav_active_gh_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr nav_plan_gh_;
  bool nav_cancel_pending_{false};
  std::chrono::steady_clock::time_point nav_deadline_{};

  std::shared_ptr<MoveItGh> moveit_active_gh_;
  rclcpp_action::ClientGoalHandle<MoveItMove>::SharedPtr moveit_plan_gh_;
  bool moveit_cancel_pending_{false};
  std::chrono::steady_clock::time_point moveit_deadline_{};

  rclcpp::TimerBase::SharedPtr watch_timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
};

}  // namespace ylr1d_decision