#ifndef YLR1D_PLAN_NAV__CMD_VEL_BRIDGE_HPP_
#define YLR1D_PLAN_NAV__CMD_VEL_BRIDGE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ylr1d_translate/action/chassis_move.hpp>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "ylr1d_plan_nav/command_converter.hpp"

namespace ylr1d_plan_nav {

using ChassisMove = ylr1d_translate::action::ChassisMove;
using GoalHandle = rclcpp_action::ClientGoalHandle<ChassisMove>;

/// nav2 cmd_vel → 转译层 ChassisMove 桥接节点（规划层 P2，2026-08-16）。
/// **指令转换逻辑在 CommandConverter**（command_converter.hpp，纯逻辑可自测）；
/// 本节点只做 ROS 通信骨架：订阅 cmd_vel → 喂给转换器 → 把 MotionCommand 发成
/// action + 维护 goal 生命周期。改转换逻辑（复杂分段等）只换 converter 实现，
/// 本节点与 ROS 通信不动。详见 cmd_vel_bridge.cpp 顶部注释。
class CmdVelBridge : public rclcpp::Node {
public:
  explicit CmdVelBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCmdVel(const geometry_msgs::msg::Twist & tw);
  void tick();
  void sendGoal(const MotionCommand & cmd);

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp_action::Client<ChassisMove>::SharedPtr chassis_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mtx_;
  std::unique_ptr<CommandConverter> converter_;  // 指令转换模块（默认分段状态机）

  GoalHandle::SharedPtr active_goal_;
  bool goal_done_{true};
  bool goal_pending_{false};        // 已发送但尚未收到 goal_response（在途）
  std::string last_phase_;
  std::chrono::steady_clock::time_point pending_since_{};  // 在途标志置位时刻（超时看门狗）
  std::chrono::steady_clock::time_point last_cmd_vel_ts_{};  // 最近 cmd_vel 时刻（断流检测）
  bool cmd_stale_prev_{false};      // 上一 tick 是否断流（状态沿，只告警一次）
};

}  // namespace ylr1d_plan_nav

#endif  // YLR1D_PLAN_NAV__CMD_VEL_BRIDGE_HPP_