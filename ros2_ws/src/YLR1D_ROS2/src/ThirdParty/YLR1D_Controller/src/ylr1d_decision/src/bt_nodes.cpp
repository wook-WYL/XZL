#include "ylr1d_decision/middle/bt_nodes.hpp"
#include "ylr1d_decision/middle/tf_helper.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <utility>

namespace ylr1d_decision {

using PlanNavigate = ylr1d_decision::action::PlanNavigate;
using PlanMoveIt = ylr1d_decision::action::PlanMoveIt;

namespace {
constexpr std::chrono::seconds kActionTimeout{300};  // 内部 action 等待超时（M1；WSL 重负载导航慢，须放宽）
double normalizeAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// action 结果经 result_callback 桥到原子状态（本版本 ClientGoalHandle::async_get_result 为 private）
struct ActionOutcome {
  std::atomic<bool> done{false};
  bool success{false};
  std::string message;
};
}  // namespace

// ── NavigateToPoseNode：底座相对移动（融合 TF 当前位姿 + 增量 -> 绝对目标）──
BT::PortsList NavigateToPoseNode::providedPorts() {
  return {BT::InputPort<double>("dx"), BT::InputPort<double>("dy"),
          BT::InputPort<double>("dtheta")};
}

NavigateToPoseNode::NavigateToPoseNode(const std::string & name,
                                       const BT::NodeConfiguration & config,
                                       std::shared_ptr<BtContext> ctx)
  : BT::AsyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus NavigateToPoseNode::tick() {
  if (isHaltRequested()) return BT::NodeStatus::IDLE;  // halt 后不再重入
  double dx = 0.0, dy = 0.0, dtheta = 0.0;
  if (!getInput("dx", dx) || !getInput("dy", dy) || !getInput("dtheta", dtheta)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "NavigateToPose: 端口读取失败");
    return BT::NodeStatus::FAILURE;
  }
  // 融合信息：读当前底座位姿（map 系）
  double x = 0.0, y = 0.0, yaw = 0.0;
  if (!ctx_->tf || !TfHelper(ctx_->tf).lookupBasePose(x, y, yaw)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "NavigateToPose: TF map->Link_Base 不可用");
    return BT::NodeStatus::FAILURE;
  }
  const double target_yaw = normalizeAngle(yaw + dtheta);

  PlanNavigate::Goal goal;
  goal.target.header.frame_id = "map";
  goal.target.pose.position.x = x + dx;
  goal.target.pose.position.y = y + dy;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, target_yaw);
  goal.target.pose.orientation = tf2::toMsg(q);
  RCLCPP_INFO(ctx_->node->get_logger(),
              "NavigateToPose: cur=(%.3f,%.3f,%.3f) + d=(%.3f,%.3f,%.3f) -> target=(%.3f,%.3f,%.3f)",
              x, y, yaw, dx, dy, dtheta, goal.target.pose.position.x, goal.target.pose.position.y,
              target_yaw);

  // 发内部 action（异步，result 经回调桥到原子状态；AsyncActionNode 的 tick 在独立线程跑）
  auto outcome = std::make_shared<ActionOutcome>();
  auto opts = rclcpp_action::Client<PlanNavigate>::SendGoalOptions();
  opts.result_callback = [outcome](
      const rclcpp_action::ClientGoalHandle<PlanNavigate>::WrappedResult & wrapped) {
    outcome->success =
        (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result->success);
    outcome->message = wrapped.result->message;
    outcome->done.store(true);
  };
  auto send_fut = ctx_->plan_nav->async_send_goal(goal, opts);
  const auto deadline = std::chrono::steady_clock::now() + kActionTimeout;
  while (send_fut.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      RCLCPP_WARN(ctx_->node->get_logger(), "NavigateToPose: 等待响应被打断/超时");
      return BT::NodeStatus::IDLE;
    }
  }
  auto gh = send_fut.get();
  if (!gh) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "NavigateToPose: 内部导航目标被拒（下层不可用?）");
    return BT::NodeStatus::FAILURE;
  }
  while (!outcome->done.load()) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      ctx_->plan_nav->async_cancel_goal(gh);
      return BT::NodeStatus::IDLE;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (outcome->success) return BT::NodeStatus::SUCCESS;
  RCLCPP_WARN(ctx_->node->get_logger(), "NavigateToPose: 失败 %s", outcome->message.c_str());
  return BT::NodeStatus::FAILURE;
}

void NavigateToPoseNode::halt() { BT::AsyncActionNode::halt(); }

// ── MoveItMoveNode：机械臂末端相对移动（TF 当前末端 + 平移增量 + Δrpy 四元数合成）──
BT::PortsList MoveItMoveNode::providedPorts() {
  return {BT::InputPort<int>("part"), BT::InputPort<double>("dx"), BT::InputPort<double>("dy"),
          BT::InputPort<double>("dz"), BT::InputPort<double>("droll"),
          BT::InputPort<double>("dpitch"), BT::InputPort<double>("dyaw")};
}

MoveItMoveNode::MoveItMoveNode(const std::string & name, const BT::NodeConfiguration & config,
                               std::shared_ptr<BtContext> ctx)
  : BT::AsyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus MoveItMoveNode::tick() {
  if (isHaltRequested()) return BT::NodeStatus::IDLE;  // halt 后不再重入
  int part = 1;
  double dx = 0.0, dy = 0.0, dz = 0.0, droll = 0.0, dpitch = 0.0, dyaw = 0.0;
  if (!getInput("part", part) || !getInput("dx", dx) || !getInput("dy", dy) ||
      !getInput("dz", dz) || !getInput("droll", droll) || !getInput("dpitch", dpitch) ||
      !getInput("dyaw", dyaw)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "MoveItMove: 端口读取失败");
    return BT::NodeStatus::FAILURE;
  }
  if (part != 1 && part != 2) {
    RCLCPP_WARN(ctx_->node->get_logger(), "MoveItMove: part=%d 非法（1=左 2=右）", part);
    return BT::NodeStatus::FAILURE;
  }
  // 融合信息：读当前末端位姿（Link_Base 系，TF 已发布，无需手写 FK）
  geometry_msgs::msg::Pose cur;
  if (!ctx_->tf || !TfHelper(ctx_->tf).lookupEePose(part, cur)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "MoveItMove: TF Link_Base->末端 不可用");
    return BT::NodeStatus::FAILURE;
  }
  // 姿态增量：当前四元数 ⊗ Δrpy 四元数（直接转四元数合成）
  tf2::Quaternion cur_q(cur.orientation.x, cur.orientation.y, cur.orientation.z,
                        cur.orientation.w);
  tf2::Quaternion dq;
  dq.setRPY(droll, dpitch, dyaw);
  tf2::Quaternion target_q = (cur_q * dq).normalized();

  PlanMoveIt::Goal goal;
  goal.part = static_cast<int8_t>(part);
  goal.pose.header.frame_id = "Link_Base";
  goal.pose.pose.position.x = cur.position.x + dx;
  goal.pose.pose.position.y = cur.position.y + dy;
  goal.pose.pose.position.z = cur.position.z + dz;
  goal.pose.pose.orientation = tf2::toMsg(target_q);
  goal.gripper_mode = -1;
  RCLCPP_INFO(ctx_->node->get_logger(),
              "MoveItMove: part=%d cur=(%.3f,%.3f,%.3f) + d=(%.3f,%.3f,%.3f) rpy=(%.3f,%.3f,%.3f) "
              "-> target=(%.3f,%.3f,%.3f)",
              part, cur.position.x, cur.position.y, cur.position.z, dx, dy, dz, droll, dpitch,
              dyaw, goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.position.z);

  auto outcome = std::make_shared<ActionOutcome>();
  auto opts = rclcpp_action::Client<PlanMoveIt>::SendGoalOptions();
  opts.result_callback = [outcome](
      const rclcpp_action::ClientGoalHandle<PlanMoveIt>::WrappedResult & wrapped) {
    outcome->success =
        (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result->success);
    outcome->message = wrapped.result->message;
    outcome->done.store(true);
  };
  auto send_fut = ctx_->plan_moveit->async_send_goal(goal, opts);
  const auto deadline = std::chrono::steady_clock::now() + kActionTimeout;
  while (send_fut.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      RCLCPP_WARN(ctx_->node->get_logger(), "MoveItMove: 等待响应被打断/超时");
      return BT::NodeStatus::IDLE;
    }
  }
  auto gh = send_fut.get();
  if (!gh) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "MoveItMove: 内部目标被拒（下层不可用?）");
    return BT::NodeStatus::FAILURE;
  }
  while (!outcome->done.load()) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      ctx_->plan_moveit->async_cancel_goal(gh);
      return BT::NodeStatus::IDLE;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (outcome->success) return BT::NodeStatus::SUCCESS;
  RCLCPP_WARN(ctx_->node->get_logger(), "MoveItMove: 失败 %s", outcome->message.c_str());
  return BT::NodeStatus::FAILURE;
}

void MoveItMoveNode::halt() { BT::AsyncActionNode::halt(); }

// ── TorsoAimNode：躯干瞄准（输入 map 系瞄准点，TF 转 Link_Base -> part=0 目标）──
BT::PortsList TorsoAimNode::providedPorts() {
  return {BT::InputPort<double>("aim_x"), BT::InputPort<double>("aim_y"),
          BT::InputPort<double>("aim_z")};
}

TorsoAimNode::TorsoAimNode(const std::string & name, const BT::NodeConfiguration & config,
                           std::shared_ptr<BtContext> ctx)
  : BT::AsyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus TorsoAimNode::tick() {
  if (isHaltRequested()) return BT::NodeStatus::IDLE;  // halt 后不再重入
  double ax = 0.0, ay = 0.0, az = 0.0;
  if (!getInput("aim_x", ax) || !getInput("aim_y", ay) || !getInput("aim_z", az)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "TorsoAim: 端口读取失败");
    return BT::NodeStatus::FAILURE;
  }
  // 融合信息：瞄准点（map 系）-> Link_Base 系（moveit_goal_server part=0 按 Link_Base 系解算）
  double bx = 0.0, by = 0.0, bz = 0.0;
  if (!ctx_->tf || !TfHelper(ctx_->tf).lookupPointInBase(ax, ay, az, bx, by, bz)) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "TorsoAim: TF map->Link_Base 不可用");
    return BT::NodeStatus::FAILURE;
  }

  PlanMoveIt::Goal goal;
  goal.part = 0;
  goal.pose.header.frame_id = "Link_Base";
  goal.pose.pose.position.x = bx;
  goal.pose.pose.position.y = by;
  goal.pose.pose.position.z = bz;
  goal.pose.pose.orientation.w = 1.0;  // 姿态由 plan 层 torso_aim 解算生成，输入忽略
  goal.gripper_mode = -1;
  RCLCPP_INFO(ctx_->node->get_logger(),
              "TorsoAim: aim_map=(%.3f,%.3f,%.3f) -> base=(%.3f,%.3f,%.3f) (part=0)",
              ax, ay, az, bx, by, bz);

  auto outcome = std::make_shared<ActionOutcome>();
  auto opts = rclcpp_action::Client<PlanMoveIt>::SendGoalOptions();
  opts.result_callback = [outcome](
      const rclcpp_action::ClientGoalHandle<PlanMoveIt>::WrappedResult & wrapped) {
    outcome->success =
        (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result->success);
    outcome->message = wrapped.result->message;
    outcome->done.store(true);
  };
  auto send_fut = ctx_->plan_moveit->async_send_goal(goal, opts);
  const auto deadline = std::chrono::steady_clock::now() + kActionTimeout;
  while (send_fut.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      RCLCPP_WARN(ctx_->node->get_logger(), "TorsoAim: 等待响应被打断/超时");
      return BT::NodeStatus::IDLE;
    }
  }
  auto gh = send_fut.get();
  if (!gh) {
    RCLCPP_ERROR(ctx_->node->get_logger(), "TorsoAim: 内部目标被拒（下层不可用?）");
    return BT::NodeStatus::FAILURE;
  }
  while (!outcome->done.load()) {
    if (isHaltRequested() || std::chrono::steady_clock::now() > deadline) {
      ctx_->plan_moveit->async_cancel_goal(gh);
      return BT::NodeStatus::IDLE;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (outcome->success) return BT::NodeStatus::SUCCESS;
  RCLCPP_WARN(ctx_->node->get_logger(), "TorsoAim: 失败 %s", outcome->message.c_str());
  return BT::NodeStatus::FAILURE;
}

void TorsoAimNode::halt() { BT::AsyncActionNode::halt(); }

}  // namespace ylr1d_decision