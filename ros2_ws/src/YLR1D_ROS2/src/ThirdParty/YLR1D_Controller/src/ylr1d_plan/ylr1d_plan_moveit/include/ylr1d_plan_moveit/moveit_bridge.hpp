#ifndef YLR1D_PLAN_MOVEIT__MOVEIT_BRIDGE_HPP_
#define YLR1D_PLAN_MOVEIT__MOVEIT_BRIDGE_HPP_

// moveit_bridge —— MoveIt 规划 → 转译层 ArmMove/GripperMove（规划层 P4，2026-08-17）。
//
// 定位（与 cmd_vel_bridge 对称）：MoveIt move_group 只负责"算"（IK + 避障规划），
// 执行走转译层（ArmMove 整组关节位置 / GripperMove 夹爪），不绕开既有控制闭环。
//
// P4 多组：接口带 part（0=躯干 1=左臂 2=右臂，与转译层 ArmMove 一致）路由，话题统一
// /plan/moveit/ 前缀；规划**不走 MoveGroupInterface**（多实例内部 executor 与主 spin
// 冲突实测卡死），改用 move_group 的底层服务：
//   /compute_ik（avoid_collisions=true 求无碰撞 IK 解）→ /plan_kinematic_path（关节目标）。
// 位姿目标统一 Link_Base 系（机器人基座系），躯干/左右臂一致。
// grasp_goal 一键宏已删除（2026-08-18）：决策层用 moveit_goal + gripper_goal 原子接口编排。

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_motion_plan.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <ylr1d_translate/action/arm_move.hpp>
#include <ylr1d_translate/action/gripper_move.hpp>
#include <ylr1d_plan_moveit/msg/move_it_goal.hpp>
#include <ylr1d_plan_moveit/msg/gripper_goal.hpp>
#include <ylr1d_plan_moveit/msg/move_it_control.hpp>
#include <ylr1d_plan_moveit/msg/plan_move_result.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "ylr1d_plan_moveit/trajectory_discretizer.hpp"

namespace ylr1d_plan_moveit {

// part 常量（与转译层 ArmMove/GripperMove 一致）
constexpr int8_t kPartTorso = 0;
constexpr int8_t kPartLeftArm = 1;
constexpr int8_t kPartRightArm = 2;

// /plan/moveit/result 的 kind（PlanMoveResult）：0=臂/躯干段 1=夹爪段
constexpr int8_t kResultKindArm = 0;
constexpr int8_t kResultKindGripper = 1;

// 规划组关节（与 gen_moveit_config.py PLANNING_GROUPS / SRDF 顺序一致）
inline const std::map<std::string, std::vector<std::string>> & kGroupJoints() {
  static const std::map<std::string, std::vector<std::string>> g = {
      {"torso", {"Joint_Base_to_Body1", "Joint_Body1_to_Body2",
                 "Joint_Body2_to_Body3", "Joint_Body3_to_Body4"}},
      {"left_arm", {"Joint_Body2_to_LeftArm1", "Joint_LeftArm1_to_LeftArm2",
                    "Joint_LeftArm2_to_LeftArm3", "Joint_LeftArm3_to_LeftArm4",
                    "Joint_LeftArm4_to_LeftArm5", "Joint_LeftArm5_to_LeftArm6",
                    "Joint_LeftArm6_to_LeftArm7"}},
      {"right_arm", {"Joint_Body2_to_RightArm1", "Joint_RightArm1_to_RightArm2",
                     "Joint_RightArm2_to_RightArm3", "Joint_RightArm3_to_RightArm4",
                     "Joint_RightArm4_to_RightArm5", "Joint_RightArm5_to_RightArm6",
                     "Joint_RightArm6_to_RightArm7"}},
  };
  return g;
}

class MoveItBridge : public rclcpp::Node {
public:
  explicit MoveItBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void init();

private:
  using ArmMove = ylr1d_translate::action::ArmMove;
  using ArmGoalHandle = rclcpp_action::ClientGoalHandle<ArmMove>;
  using MoveItGoal = ylr1d_plan_moveit::msg::MoveItGoal;
  using GripperGoal = ylr1d_plan_moveit::msg::GripperGoal;
  using MoveItControl = ylr1d_plan_moveit::msg::MoveItControl;
  using PlanMoveResult = ylr1d_plan_moveit::msg::PlanMoveResult;

  // ── 目标回调 ──
  void onGoal(const MoveItGoal::SharedPtr msg);           // /plan/moveit/moveit_goal
  void onGripperGoal(const GripperGoal::SharedPtr msg);   // /plan/moveit/gripper_goal
  void onControl(const MoveItControl::SharedPtr msg);     // /plan/moveit/control（cancel 等）

  // ── 规划/执行（全异步：IK/plan 服务响应由主 spin 处理回调推进，绝不阻塞回调线程）──
  void planToPoseAsync(const std::string & group, const geometry_msgs::msg::PoseStamped & pose,
                       uint64_t cid, std::function<void(bool)> on_done);
  void planToJointsAsync(const std::string & group, const std::vector<double> & positions,
                         uint64_t cid, std::function<void(bool)> on_done);
  void executeTrajectory(const moveit_msgs::msg::RobotTrajectory & traj, uint64_t cid);
  void sendNextWaypoint(uint64_t cid);
  void sendWaypoint(const std::vector<double> & positions, uint64_t cid);
  void sendGripper(int8_t part, bool open, uint64_t cid);  // 独立夹爪开合
  /// 发布 /plan/moveit/result（结构化 PlanMoveResult；kind 0=臂/躯干 1=夹爪）。
  void publish_result(int8_t kind, int8_t part, bool ok, const std::string & detail);
  /// 中止执行链（waypoint 失败 / goal 被拒）：释放在途 + 清队列 + 发失败结果。
  void abort_chain(const std::string & reason);

  // part → 规划组名（0→torso 1→left_arm 2→right_arm）
  std::string groupForPart(int8_t part) const;

  // ── 成员 ──
  int8_t current_part_{kPartLeftArm};  // 当前执行目标的 part（ArmMove 用）
  std::string goal_group_;             // 当前执行目标组名（结果消息用）
  bool processing_{false};             // 在途标志：有目标规划/执行中则忽略新目标

  // 轨迹离散（模块化，可替换实现）
  std::unique_ptr<TrajectoryDiscretizer> discretizer_;

  // move_group 服务（IK + 规划）+ 转译层 action client
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetMotionPlan>::SharedPtr plan_client_;
  rclcpp_action::Client<ArmMove>::SharedPtr arm_client_;
  using GripperMove = ylr1d_translate::action::GripperMove;
  using GripperGoalHandle = rclcpp_action::ClientGoalHandle<GripperMove>;
  rclcpp_action::Client<GripperMove>::SharedPtr gripper_client_;

  // 目标订阅（/plan/moveit/*）
  rclcpp::Subscription<MoveItGoal>::SharedPtr goal_sub_;
  rclcpp::Subscription<GripperGoal>::SharedPtr gripper_goal_sub_;
  rclcpp::Subscription<MoveItControl>::SharedPtr control_sub_;  // /plan/moveit/control（cancel）
  // 规划结果反馈（/plan/moveit/result：结构化 PlanMoveResult，moveit_goal_server 消费）
  rclcpp::Publisher<PlanMoveResult>::SharedPtr result_pub_;
  // 目标链代数：新目标/取消都自增，回调持捕获值比对，失配即丢弃（取消后旧链回调不续链）。
  uint64_t chain_id_{0};
  // 在途夹爪 goal（供 cancel 取消；sendGripper 持有，结果回调释放）
  GripperGoalHandle::SharedPtr active_gripper_goal_;

  // 关节状态（start state 单一来源：感知层清洗后的 /perception/sensors/joint_states）
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  sensor_msgs::msg::JointState::SharedPtr latest_js_;
  std::mutex js_mutex_;

  // 规划看门狗（move_group 服务挂起时兜底，避免永久卡在 processing_）
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  bool planning_inflight_{false};                          // IK/plan 请求在途
  std::chrono::steady_clock::time_point planning_start_{}; // 在途起始时刻
  std::function<void(bool)> planning_done_;                // 在途目标的 on_done（看门狗用）

  // 执行队列
  std::vector<std::vector<double>> waypoints_;
  size_t waypoint_idx_{0};
};

}  // namespace ylr1d_plan_moveit

#endif  // YLR1D_PLAN_MOVEIT__MOVEIT_BRIDGE_HPP_