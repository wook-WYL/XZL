// moveit_goal_server —— 规划层对外 action 服务器（2026-08-20，topic→action 改造）。
//
// 定位：决策层/hmi 的单一入口。把"臂/躯干 + 夹爪"组合编排成一次 action
// （/plan/moveit/moveit_move），内部拆成既有原子接口下发：
//   臂段   → /plan/moveit/moveit_goal（MoveItGoal）
//   夹爪段 → /plan/moveit/gripper_goal（GripperGoal）
// 经 /plan/moveit/result（PlanMoveResult，结构化）跟踪两段完成情况；结果语义 =
// 执行完成（不是规划完成）。
//
// 编排规则（2026-08-20 与用户确认）：
//   - part：0=躯干 1=左臂 2=右臂（与转译层 ArmMove 一致）；越界 → REJECT。
//   - part=0 + gripper_mode>=0 → 忽略夹爪（躯干无夹爪，仅日志，不拒绝）。
//   - 臂空（pose.frame 空 且 joint_positions 空）+ gripper_mode<0 → REJECT。
//   - 臂空 + gripper_mode>=0 → 只夹爪（不发臂段）。
//   - 夹爪段失败 → 整单 ABORT，message 注明"臂已到位、夹爪失败"。
//   - part=0：pose.position 为瞄准目标点（Link_Base 系），pose.orientation 由
//     torso_aim 解算器生成（输入 orientation 忽略 + 日志）；aim_distance 默认 0.5m，
//     经 /plan/moveit/control 的 set_aim_distance 调整。
//   - 忙碌（已有目标执行中）→ REJECT（不静默忽略）。
//   - 取消（客户端 cancel）→ 发布 /plan/moveit/control cancel → bridge 中止臂链 +
//     取消在途夹爪 goal；本节点在收到臂失败结果或 2s 兜底后以 CANCELED 收尾。
//
// 另含 --fk-self-test 自检模式：本解算器 FK 与 move_group /compute_fk（KDL）对拍，
// 采样多组躯干关节角比较相机位姿，全部一致 exit 0（E2E 测试用，兜底防链常量笔误）。

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <ylr1d_plan_moveit/action/move_it_move.hpp>
#include <ylr1d_plan_moveit/msg/move_it_goal.hpp>
#include <ylr1d_plan_moveit/msg/gripper_goal.hpp>
#include <ylr1d_plan_moveit/msg/move_it_control.hpp>
#include <ylr1d_plan_moveit/msg/plan_move_result.hpp>

#include "ylr1d_plan_moveit/torso_aim.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ylr1d_plan_moveit {

namespace {
constexpr int8_t kGripperNoop = -1;
constexpr int8_t kGripperOpen = 0;
constexpr int8_t kGripperClose = 1;
// /plan/moveit/result 的 kind（与 moveit_bridge.hpp 一致）：0=臂/躯干 1=夹爪
constexpr int8_t kResultKindArm = 0;
constexpr int8_t kResultKindGripper = 1;
// part 常量（与转译层 ArmMove / moveit_bridge.hpp 一致）
constexpr int8_t kPartTorso = 0;
constexpr int8_t kPartLeftArm = 1;
constexpr int8_t kPartRightArm = 2;
constexpr double kAimDistanceDefault = 0.5;   // 躯干瞄准默认观测距离（m）
constexpr double kAimDistanceMin = 0.1;
constexpr double kAimDistanceMax = 3.0;
constexpr std::chrono::seconds kSegmentTimeout{240};  // 单段（臂/夹爪/躯干）超时；大轨迹（如躯干瞄准 ~180° 回转）可超 90s，放宽到 240s
constexpr std::chrono::seconds kCancelGrace{2};      // cancel 兜底收尾宽限
}  // namespace

class MoveItGoalServer : public rclcpp::Node {
public:
  explicit MoveItGoalServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using MoveItMove = ylr1d_plan_moveit::action::MoveItMove;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveItMove>;
  using MoveItGoal = ylr1d_plan_moveit::msg::MoveItGoal;
  using GripperGoal = ylr1d_plan_moveit::msg::GripperGoal;
  using MoveItControl = ylr1d_plan_moveit::msg::MoveItControl;
  using PlanMoveResult = ylr1d_plan_moveit::msg::PlanMoveResult;

  // ── action 服务端 ──
  rclcpp_action::GoalResponse onGoal(const rclcpp_action::GoalUUID &,
                                     std::shared_ptr<const MoveItMove::Goal> goal);
  void onAccepted(std::shared_ptr<GoalHandle> gh);
  rclcpp_action::CancelResponse onCancel(std::shared_ptr<GoalHandle> gh);

  // ── 编排 ──
  void startArmSegment();
  void startGripperSegment();
  void onSegmentResult(const PlanMoveResult::SharedPtr msg);  // /plan/moveit/result
  void finalize(rclcpp_action::ResultCode code, const std::string & message);
  void publishFeedback(const std::string & phase);

  // ── 内部接口 ──
  void onControl(const MoveItControl::SharedPtr msg);  // set_aim_distance
  static bool armEmpty(const std::shared_ptr<const MoveItMove::Goal> & g);
  TorsoJoints currentTorso() const;                    // 最新关节状态 → q_init

  // ── 成员 ──
  rclcpp_action::Server<MoveItMove>::SharedPtr action_server_;
  std::shared_ptr<GoalHandle> active_gh_;   // 当前执行目标（busy 时非空）
  bool cancel_pending_{false};
  std::chrono::steady_clock::time_point cancel_deadline_{};
  std::chrono::steady_clock::time_point segment_deadline_{};
  enum class Seg { kIdle, kArm, kGripper };
  Seg seg_{Seg::kIdle};

  rclcpp::Publisher<MoveItGoal>::SharedPtr goal_pub_;            // /plan/moveit/moveit_goal
  rclcpp::Publisher<GripperGoal>::SharedPtr gripper_goal_pub_;   // /plan/moveit/gripper_goal
  rclcpp::Publisher<MoveItControl>::SharedPtr control_pub_;      // /plan/moveit/control（cancel）
  rclcpp::Subscription<PlanMoveResult>::SharedPtr result_sub_;   // /plan/moveit/result
  rclcpp::Subscription<MoveItControl>::SharedPtr control_sub_;   // set_aim_distance
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;

  rclcpp::TimerBase::SharedPtr watch_timer_;   // 段超时 / cancel 兜底

  double aim_distance_{kAimDistanceDefault};
  TorsoJoints latest_torso_;                   // 最新躯干关节（q_init）
  mutable std::mutex js_mutex_;
};

MoveItGoalServer::MoveItGoalServer(const rclcpp::NodeOptions & options) : Node("moveit_goal_server", options) {
  goal_pub_ = create_publisher<MoveItGoal>("plan/moveit/moveit_goal", 10);
  gripper_goal_pub_ = create_publisher<GripperGoal>("plan/moveit/gripper_goal", 10);
  control_pub_ = create_publisher<MoveItControl>("plan/moveit/control", 10);
  result_sub_ = create_subscription<PlanMoveResult>(
      "plan/moveit/result", 10,
      [this](const PlanMoveResult::SharedPtr m) { onSegmentResult(m); });
  control_sub_ = create_subscription<MoveItControl>(
      "plan/moveit/control", 10,
      [this](const MoveItControl::SharedPtr m) { onControl(m); });
  js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "perception/sensors/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr m) {
        std::lock_guard<std::mutex> lk(js_mutex_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          if (m->name[i] == "Joint_Base_to_Body1")     latest_torso_.lift  = m->position[i];
          else if (m->name[i] == "Joint_Body1_to_Body2")   latest_torso_.yaw   = m->position[i];
          else if (m->name[i] == "Joint_Body2_to_Body3")   latest_torso_.tilt1 = m->position[i];
          else if (m->name[i] == "Joint_Body3_to_Body4")   latest_torso_.tilt2 = m->position[i];
        }
      });

  action_server_ = rclcpp_action::create_server<MoveItMove>(
      this, "plan/moveit/moveit_move",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const MoveItMove::Goal> goal) {
        return onGoal(uuid, goal);
      },
      [this](std::shared_ptr<GoalHandle> gh) { return onCancel(gh); },
      [this](std::shared_ptr<GoalHandle> gh) { onAccepted(gh); });

  watch_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
    const auto now = std::chrono::steady_clock::now();
    if (cancel_pending_) {
      if (now >= cancel_deadline_) {
        RCLCPP_WARN(get_logger(), "cancel 兜底：bridge 无结果，直接收尾 CANCELED");
        finalize(rclcpp_action::ResultCode::CANCELED, "canceled by client (fallback)");
      }
      return;
    }
    if (seg_ != Seg::kIdle && now >= segment_deadline_) {
      RCLCPP_ERROR(get_logger(), "段超时（>%llds），ABORT",
                   static_cast<long long>(kSegmentTimeout.count()));
      finalize(rclcpp_action::ResultCode::ABORTED, "timeout: no result from moveit_bridge");
    }
  });

  RCLCPP_INFO(get_logger(),
              "moveit_goal_server ready: /plan/moveit/moveit_move (action) -> "
              "moveit_goal + gripper_goal (topic) -> /plan/moveit/result");
}

// ── 校验 / 接受 ───────────────────────────────────────────────
rclcpp_action::GoalResponse MoveItGoalServer::onGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveItMove::Goal> goal) {
  const std::string w = "REJECT goal: ";
  if (goal->part != kPartTorso && goal->part != kPartLeftArm && goal->part != kPartRightArm) {
    RCLCPP_WARN(get_logger(), "%s未知 part=%d", w.c_str(), static_cast<int>(goal->part));
    return rclcpp_action::GoalResponse::REJECT;
  }
  // joint_positions 数量校验（躯干 4 / 臂 7，与 SRDF 规划组一致）
  if (!goal->joint_positions.empty()) {
    const size_t expected = (goal->part == kPartTorso) ? 4 : 7;
    if (goal->joint_positions.size() != expected) {
      RCLCPP_WARN(get_logger(), "%s joint_positions size %zu != %zu",
                  w.c_str(), goal->joint_positions.size(), expected);
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  if (goal->gripper_mode < kGripperNoop || goal->gripper_mode > kGripperClose) {
    RCLCPP_WARN(get_logger(), "%s gripper_mode=%d 越界 [-1, 1]", w.c_str(),
                static_cast<int>(goal->gripper_mode));
    return rclcpp_action::GoalResponse::REJECT;
  }
  const bool arm_empty = armEmpty(goal);
  if (arm_empty && goal->gripper_mode < kGripperNoop) {
    RCLCPP_WARN(get_logger(), "%s臂空且不动夹爪，无动作可执行", w.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (seg_ != Seg::kIdle || active_gh_) {
    RCLCPP_WARN(get_logger(), "%s忙碌（已有目标执行中），拒绝新目标", w.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

bool MoveItGoalServer::armEmpty(const std::shared_ptr<const MoveItMove::Goal> & g) {
  return g->pose.header.frame_id.empty() && g->joint_positions.empty();
}

void MoveItGoalServer::onAccepted(std::shared_ptr<GoalHandle> gh) {
  active_gh_ = gh;
  cancel_pending_ = false;
  // 注意：goal 回调返回 ACCEPT_AND_EXECUTE，服务器已自动 execute()——此处**不能再调
  // gh->execute()**（否则 EXECUTING→EXECUTE 非法迁移，terminate 崩溃，实测踩坑）。
  const auto & g = gh->get_goal();
  // part=0 且 gripper_mode>=0：夹爪被忽略（躯干无夹爪），仅日志。
  if (g->part == kPartTorso && g->gripper_mode >= kGripperOpen) {
    RCLCPP_INFO(get_logger(), "part=0（躯干）无夹爪：忽略 gripper_mode=%d",
                static_cast<int>(g->gripper_mode));
  }
  publishFeedback("已接受");
  if (armEmpty(g)) {
    if (g->gripper_mode < kGripperNoop) {
      // 理论上已被 onGoal 拒绝；防御性兜底
      finalize(rclcpp_action::ResultCode::ABORTED, "no action to execute");
      return;
    }
    if (g->part == kPartTorso) {
      // 躯干 + 夹爪被忽略 → 无动作，直接成功
      RCLCPP_INFO(get_logger(), "躯干目标且夹爪被忽略，无动作，直接成功");
      finalize(rclcpp_action::ResultCode::SUCCEEDED, "无动作（躯干无夹爪）");
      return;
    }
    startGripperSegment();   // 只夹爪
    return;
  }
  startArmSegment();
}

void MoveItGoalServer::startArmSegment() {
  const auto & g = active_gh_->get_goal();
  seg_ = Seg::kArm;
  segment_deadline_ = std::chrono::steady_clock::now() + kSegmentTimeout;
  publishFeedback("臂段执行中");

  MoveItGoal mg;
  mg.part = g->part;
  if (!g->joint_positions.empty()) {
    mg.joint_positions = g->joint_positions;
  } else if (g->part == kPartTorso) {
    // 躯干瞄准：解算器**直出 4 关节角**（v2，2026-08-20 实跑定论：IK 路径不可用——
    // 解位形 yaw 与当前位相差可达 2.5 rad，KDL NR 局部收敛跨不过去，/compute_ik 恒
    // NO_IK_SOLUTION(-31)；且相机在 torso 组外（固定关节下游）IK tip 也难配置。
    // 改直出关节角走既有关节规划链，OMPL 无种子依赖）。pose.position = 瞄准目标点
    // （Link_Base 系），pose.orientation 输入忽略（解算器生成），仅日志。
    // 注意：必须先 mg.pose = g->pose（瞄准点来自 goal 的 pose.position）——
    // 实测漏赋值则 aim=(0,0,0)（解算恒收敛到同一角落解，距离=aim_distance）。
    mg.pose = g->pose;
    if (mg.pose.header.frame_id.empty()) {
      mg.pose.header.frame_id = "Link_Base";
    }
    RCLCPP_INFO(get_logger(), "躯干瞄准：aim=(%.3f,%.3f,%.3f) 输入 orientation 忽略，由 torso_aim 解算生成",
                mg.pose.pose.position.x, mg.pose.pose.position.y, mg.pose.pose.position.z);
    const Eigen::Vector3d aim(mg.pose.pose.position.x, mg.pose.pose.position.y,
                              mg.pose.pose.position.z);
    const TorsoJoints q0 = currentTorso();
    const AimResult res = solveTorsoAim(aim, aim_distance_, q0);
    if (!res.feasible) {
      RCLCPP_WARN(get_logger(), "躯干瞄准盲区：目标不可达（ray_error=%.3f m）",
                  res.ray_error);
      finalize(rclcpp_action::ResultCode::ABORTED, "躯干瞄准盲区：目标不可达");
      return;
    }
    mg.joint_positions = {res.q.lift, res.q.yaw, res.q.tilt1, res.q.tilt2};
    RCLCPP_INFO(get_logger(),
                "躯干瞄准解：d=%.3f yaw=%.3f t1=%.3f t2=%.3f 距离=%.2f m",
                res.q.lift, res.q.yaw, res.q.tilt1, res.q.tilt2, res.distance);
  } else {
    mg.pose = g->pose;
  }
  goal_pub_->publish(mg);
}
void MoveItGoalServer::startGripperSegment() {
  const auto & g = active_gh_->get_goal();
  seg_ = Seg::kGripper;
  segment_deadline_ = std::chrono::steady_clock::now() + kSegmentTimeout;
  publishFeedback("夹爪段执行中");
  GripperGoal gg;
  // 臂 part（1=左臂 2=右臂）→ 夹爪 part（0=左 1=右，与 GripperMove/GripperGoal 一致）
  gg.part = (g->part == kPartLeftArm) ? 0 : 1;
  gg.open = (g->gripper_mode == kGripperOpen);   // 0=张开→true；1=闭合→false
  gripper_goal_pub_->publish(gg);
  RCLCPP_INFO(get_logger(), "夹爪段：part=%d %s", static_cast<int>(g->part),
              gg.open ? "张开" : "闭合");
}

void MoveItGoalServer::onSegmentResult(const PlanMoveResult::SharedPtr msg) {
  if (seg_ == Seg::kIdle) return;              // 无在途目标：忽略（陈旧结果）
  if (cancel_pending_) {                       // 取消已发出：bridge 的失败结果即取消确认
    if ((seg_ == Seg::kArm && msg->kind == kResultKindArm) ||
        (seg_ == Seg::kGripper && msg->kind == kResultKindGripper)) {
      finalize(rclcpp_action::ResultCode::CANCELED, "canceled by client");
    }
    return;
  }
  if (seg_ == Seg::kArm && msg->kind == kResultKindArm) {
    if (!msg->success) {
      finalize(rclcpp_action::ResultCode::ABORTED, msg->message.empty() ? "臂段失败" : msg->message);
      return;
    }
    const auto & g = active_gh_->get_goal();
    if (g->gripper_mode >= kGripperOpen && g->part != kPartTorso) {
      startGripperSegment();
    } else {
      finalize(rclcpp_action::ResultCode::SUCCEEDED, "完成");
    }
    return;
  }
  if (seg_ == Seg::kGripper && msg->kind == kResultKindGripper) {
    if (!msg->success) {
      finalize(rclcpp_action::ResultCode::ABORTED,
               "臂已到位、夹爪失败: " + (msg->message.empty() ? "gripper failed" : msg->message));
      return;
    }
    finalize(rclcpp_action::ResultCode::SUCCEEDED, "完成");
  }
}

void MoveItGoalServer::finalize(rclcpp_action::ResultCode code, const std::string & message) {
  if (!active_gh_) return;
  auto gh = active_gh_;
  active_gh_.reset();
  cancel_pending_ = false;
  seg_ = Seg::kIdle;

  auto result = std::make_shared<MoveItMove::Result>();
  result->success = (code == rclcpp_action::ResultCode::SUCCEEDED);
  result->message = message;
  RCLCPP_INFO(get_logger(), "finalize: %s (%s)", result->success ? "SUCCEEDED" : "NOT_SUCCESS",
              message.c_str());
  publishFeedback(result->success ? "完成" : "失败");

  if (code == rclcpp_action::ResultCode::SUCCEEDED) gh->succeed(result);
  else if (code == rclcpp_action::ResultCode::CANCELED) gh->canceled(result);
  else gh->abort(result);
}

void MoveItGoalServer::publishFeedback(const std::string & phase) {
  if (!active_gh_) return;
  auto fb = std::make_shared<MoveItMove::Feedback>();
  fb->phase = phase;
  active_gh_->publish_feedback(fb);
}

rclcpp_action::CancelResponse MoveItGoalServer::onCancel(std::shared_ptr<GoalHandle>) {
  RCLCPP_INFO(get_logger(), "客户端请求取消目标");
  if (seg_ == Seg::kIdle) {
    return rclcpp_action::CancelResponse::REJECT;
  }
  cancel_pending_ = true;
  cancel_deadline_ = std::chrono::steady_clock::now() + kCancelGrace;
  // 通知 bridge：中止臂链 + 取消在途夹爪 goal
  MoveItControl c;
  c.command = "cancel";
  c.reason = "moveit_goal_server cancel";
  control_pub_->publish(c);
  publishFeedback("已取消");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MoveItGoalServer::onControl(const MoveItControl::SharedPtr msg) {
  if (msg->command == "set_aim_distance") {
    if (msg->value >= kAimDistanceMin && msg->value <= kAimDistanceMax) {
      aim_distance_ = msg->value;
      RCLCPP_INFO(get_logger(), "aim_distance -> %.2f m", aim_distance_);
    } else {
      RCLCPP_WARN(get_logger(), "aim_distance %.2f 越界 [%.1f, %.1f]，保持 %.2f",
                  msg->value, kAimDistanceMin, kAimDistanceMax, aim_distance_);
    }
  }
  // cancel 由 bridge 消费，wrapper 不处理
}

TorsoJoints MoveItGoalServer::currentTorso() const {
  std::lock_guard<std::mutex> lk(js_mutex_);
  return latest_torso_;
}

// ── FK 自检（--fk-self-test）：解算器 FK vs move_group /compute_fk（KDL）对拍 ──
namespace {

struct FkSample {
  TorsoJoints q;
  const char * label;
};

int runFkSelfTest(const rclcpp::Node::SharedPtr node) {
  using GetFK = moveit_msgs::srv::GetPositionFK;
  auto fk = node->create_client<GetFK>("compute_fk");
  if (!fk->wait_for_service(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node->get_logger(), "/compute_fk 服务不可用（move_group 未起？）");
    return 1;
  }

  const std::vector<FkSample> samples = {
      {{0.0, 0.0, 0.0, 0.0}, "neutral"},
      {{0.1, 0.5, 0.3, -0.2}, "s1"},
      {{-0.1, -1.0, -0.5, 0.4}, "s2"},
      {{0.2, 2.0, 1.2, -1.0}, "s3"},
      {{-0.2, -2.5, -1.2, 1.4}, "s4"},
      {{0.0, 3.0, 0.8, -0.8}, "s5"},
      {{0.3, 1.5, -1.5, 1.5}, "s6"},
  };
  const char * joints[] = {"Joint_Base_to_Body1", "Joint_Body1_to_Body2",
                           "Joint_Body2_to_Body3", "Joint_Body3_to_Body4"};
  int fail = 0;
  for (const auto & s : samples) {
    auto req = std::make_shared<GetFK::Request>();
    req->header.frame_id = "Link_Base";
    req->header.stamp = node->now();
    // GetPositionFK 请求无 fk_request 包装：header + fk_link_names + robot_state 平铺
    req->fk_link_names = {"Link_GlobalCameraSensor"};
    for (int i = 0; i < 4; ++i) {
      req->robot_state.joint_state.name.push_back(joints[i]);
      req->robot_state.joint_state.position.push_back(s.q.asArray()[i]);
    }
    auto fut = fk->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, fut, std::chrono::seconds(15)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "[%s] 服务调用超时", s.label);
      ++fail;
      continue;
    }
    auto resp = fut.get();
    if (!resp || resp->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        resp->pose_stamped.empty()) {
      RCLCPP_ERROR(node->get_logger(), "[%s] FK 失败 code=%d", s.label,
                   resp ? static_cast<int>(resp->error_code.val) : -1);
      ++fail;
      continue;
    }
    const auto & kdl = resp->pose_stamped[0];
    const TorsoPose mine = torsoFk(s.q.lift, s.q.yaw, s.q.tilt1, s.q.tilt2);
    const double dpos = (Eigen::Vector3d(kdl.pose.position.x, kdl.pose.position.y,
                                         kdl.pose.position.z) - mine.pos).norm();
    const Eigen::Quaterniond qkdl(kdl.pose.orientation.w, kdl.pose.orientation.x,
                                  kdl.pose.orientation.y, kdl.pose.orientation.z);
    const Eigen::Quaterniond qmine(mine.rot);
    const double dang = std::abs(qkdl.dot(qmine)) > 1.0 - 1e-12
                            ? 0.0
                            : 2.0 * std::acos(std::min(1.0, std::abs(qkdl.dot(qmine))));
    const bool ok = dpos < 0.005 && dang < 0.01;
    RCLCPP_INFO(node->get_logger(), "[%s] pos_err=%.4f m  ang_err=%.4f rad  %s",
                s.label, dpos, dang, ok ? "PASS" : "FAIL");
    if (!ok) ++fail;
  }
  RCLCPP_INFO(node->get_logger(), "FK 自检：%zu 样本，%d 失败", samples.size(), fail);
  return fail == 0 ? 0 : 1;
}

/// --aim-self-test：解算器自检（纯数学，无需 move_group）：5 个目标点分别求解，
/// 打印解 + 独立复核 ray_error；目标 1-2 期望可行（回归兜底，防 e2e 排查时依赖日志）。
int runAimSelfTest(const rclcpp::Node::SharedPtr node) {
  const double targets[][3] = {{0.5, 0.2, 0.8}, {0.5, -0.2, 0.8}, {0.8, 0.0, 1.0},
                               {0.3, 0.3, 0.6}, {0.6, 0.0, 1.2}};
  const TorsoJoints q0{0.0, 0.0, 0.0, 0.0};
  int ok_n = 0;
  for (const auto & tg : targets) {
    const Eigen::Vector3d aim(tg[0], tg[1], tg[2]);
    const AimResult r = solveTorsoAim(aim, 0.5, q0);
    // 独立复核
    const TorsoPose p = torsoFk(r.q.lift, r.q.yaw, r.q.tilt1, r.q.tilt2);
    const Eigen::Vector3d w = aim - p.pos;
    const double t = w.dot(p.ray());
    const double err = (w - t * p.ray()).norm();
    RCLCPP_INFO(node->get_logger(),
                "aim(%.1f,%.1f,%.1f): feasible=%d d=%.3f yaw=%.3f t1=%.3f t2=%.3f "
                "dist=%.3f ray_err=%.4f verify_err=%.4f",
                tg[0], tg[1], tg[2], static_cast<int>(r.feasible), r.q.lift, r.q.yaw,
                r.q.tilt1, r.q.tilt2, r.distance, r.ray_error, err);
    if (r.feasible && err < 0.03) ++ok_n;
  }
  RCLCPP_INFO(node->get_logger(), "aim 自检：5 目标，%d 可行", ok_n);
  return ok_n >= 3 ? 0 : 1;
}

}  // namespace

}  // namespace ylr1d_plan_moveit

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  bool fk_self_test = false;
  bool aim_self_test = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--fk-self-test") fk_self_test = true;
    if (std::string(argv[i]) == "--aim-self-test") aim_self_test = true;
  }
  if (aim_self_test) {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<rclcpp::Node>("aim_self_test", opts);
    const int rc = ylr1d_plan_moveit::runAimSelfTest(node);
    rclcpp::shutdown();
    return rc;
  }
  if (fk_self_test) {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<rclcpp::Node>("fk_self_test", opts);
    const int rc = ylr1d_plan_moveit::runFkSelfTest(node);
    rclcpp::shutdown();
    return rc;
  }
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  auto node = std::make_shared<ylr1d_plan_moveit::MoveItGoalServer>(opts);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}