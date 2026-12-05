#include "ylr1d_decision/bottom/plan_client.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace ylr1d_decision {

namespace {
constexpr std::chrono::seconds kNavTimeout{300};    // 导航操作超时（M1；WSL 重负载下分段导航慢，须放宽）
constexpr std::chrono::seconds kMoveItTimeout{90};  // 机械臂操作超时（对齐 plan 层单段）
constexpr std::chrono::seconds kCancelGrace{2};     // cancel 兜底收尾宽限
}  // namespace

PlanClient::PlanClient(const rclcpp::NodeOptions & options) : Node("plan_client", options) {
  // 规划层 action client（供内部 action 转发）
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");
  moveit_client_ = rclcpp_action::create_client<MoveItMove>(this, "/plan/moveit/moveit_move");

  // 内部 action server：中层 -> 下层
  nav_srv_ = rclcpp_action::create_server<PlanNavigate>(
      this, "decision/plan/navigate",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const PlanNavigate::Goal> goal) {
        return navOnGoal(uuid, goal);
      },
      [this](std::shared_ptr<NavGh> gh) { return navOnCancel(gh); },
      [this](std::shared_ptr<NavGh> gh) { navOnAccepted(gh); });

  moveit_srv_ = rclcpp_action::create_server<PlanMoveIt>(
      this, "decision/plan/moveit",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const PlanMoveIt::Goal> goal) {
        return moveitOnGoal(uuid, goal);
      },
      [this](std::shared_ptr<MoveItGh> gh) { return moveitOnCancel(gh); },
      [this](std::shared_ptr<MoveItGh> gh) { moveitOnAccepted(gh); });

  // 看门狗：操作超时（M1）+ cancel 兜底
  watch_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { onWatchdog(); });

  // 健康片段（M5，供聚合；500ms）
  health_pub_ = create_publisher<std_msgs::msg::String>("decision/health/plan_client", 10);
  health_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { publishHealth(); });

  RCLCPP_INFO(get_logger(),
              "plan_client ready: /decision/plan/navigate + /decision/plan/moveit (action) -> "
              "/navigate_to_pose + /plan/moveit/moveit_move");
}

// ── navigate（内部 action -> /navigate_to_pose）───────────────────────
rclcpp_action::GoalResponse PlanClient::navOnGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const PlanNavigate::Goal>) {
  if (nav_active_gh_) {
    RCLCPP_WARN(get_logger(), "REJECT 导航目标：忙碌（已有导航执行中）");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void PlanClient::navOnAccepted(std::shared_ptr<NavGh> gh) {
  nav_active_gh_ = gh;
  nav_cancel_pending_ = false;
  nav_deadline_ = std::chrono::steady_clock::now() + kNavTimeout;

  const auto & goal = gh->get_goal();
  auto nav_goal = NavigateToPose::Goal();
  nav_goal.pose = goal->target;
  if (nav_goal.pose.header.frame_id.empty()) nav_goal.pose.header.frame_id = "map";

  auto fb = std::make_shared<PlanNavigate::Feedback>();
  fb->phase = "导航中";
  gh->publish_feedback(fb);

  auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opts.goal_response_callback = [this, gh](auto gh_ptr) {
    if (!gh_ptr) {
      finalizeNav(gh, rclcpp_action::ResultCode::ABORTED, "plan 层导航服务不可用");
      return;
    }
    nav_plan_gh_ = gh_ptr;
  };
  // NavigateToPose.Result 是 std_msgs/Empty（无 message 字段）
  send_opts.result_callback = [this, gh](const auto & wrapped) {
    if (nav_cancel_pending_ || wrapped.code == rclcpp_action::ResultCode::CANCELED) {
      finalizeNav(gh, rclcpp_action::ResultCode::CANCELED, "已取消");
    } else if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      finalizeNav(gh, rclcpp_action::ResultCode::SUCCEEDED, "导航完成");
    } else {
      finalizeNav(gh, rclcpp_action::ResultCode::ABORTED, "导航失败");
    }
  };
  nav_client_->async_send_goal(nav_goal, send_opts);
}

rclcpp_action::CancelResponse PlanClient::navOnCancel(std::shared_ptr<NavGh>) {
  RCLCPP_INFO(get_logger(), "取消导航目标");
  if (!nav_active_gh_) return rclcpp_action::CancelResponse::REJECT;
  nav_cancel_pending_ = true;
  nav_deadline_ = std::chrono::steady_clock::now() + kCancelGrace;  // 兜底收尾宽限
  if (nav_plan_gh_) nav_client_->async_cancel_goal(nav_plan_gh_);
  else nav_client_->async_cancel_all_goals();
  auto fb = std::make_shared<PlanNavigate::Feedback>();
  fb->phase = "取消中";
  nav_active_gh_->publish_feedback(fb);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PlanClient::finalizeNav(std::shared_ptr<NavGh> gh, rclcpp_action::ResultCode code,
                             const std::string & msg) {
  if (!nav_active_gh_ || gh != nav_active_gh_) return;
  nav_active_gh_.reset();
  nav_plan_gh_.reset();
  nav_cancel_pending_ = false;

  auto result = std::make_shared<PlanNavigate::Result>();
  result->success = (code == rclcpp_action::ResultCode::SUCCEEDED);
  result->message = msg;
  RCLCPP_INFO(get_logger(), "navigate finalize: %s (%s)", result->success ? "SUCCEEDED" : "NOT_SUCCESS",
              msg.c_str());
  try {
    if (code == rclcpp_action::ResultCode::SUCCEEDED) gh->succeed(result);
    else if (code == rclcpp_action::ResultCode::CANCELED) gh->canceled(result);
    else gh->abort(result);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "navigate finalize 异常（目标可能已被客户端断开移除）: %s", e.what());
  }
}

// ── moveit（内部 action -> /plan/moveit/moveit_move）─────────────────
rclcpp_action::GoalResponse PlanClient::moveitOnGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const PlanMoveIt::Goal> goal) {
  if (moveit_active_gh_) {
    RCLCPP_WARN(get_logger(), "REJECT 机械臂目标：忙碌（已有执行中）");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->part < 0 || goal->part > 2) {  // 0=躯干（瞄准解算） 1=左臂 2=右臂
    RCLCPP_WARN(get_logger(), "REJECT part=%d（支持 0=躯干 1=左臂 2=右臂）",
                static_cast<int>(goal->part));
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->gripper_mode < -1 || goal->gripper_mode > 1) {
    RCLCPP_WARN(get_logger(), "REJECT gripper_mode=%d 越界 [-1,1]",
                static_cast<int>(goal->gripper_mode));
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void PlanClient::moveitOnAccepted(std::shared_ptr<MoveItGh> gh) {
  moveit_active_gh_ = gh;
  moveit_cancel_pending_ = false;
  moveit_deadline_ = std::chrono::steady_clock::now() + kMoveItTimeout;

  const auto & goal = gh->get_goal();
  auto mg = std::make_shared<MoveItMove::Goal>();
  mg->part = goal->part;
  mg->pose = goal->pose;
  if (mg->pose.header.frame_id.empty()) mg->pose.header.frame_id = "Link_Base";
  mg->joint_positions.clear();  // 走位姿（相对增量已由中层算成绝对位姿）
  mg->gripper_mode = goal->gripper_mode;

  auto send_opts = rclcpp_action::Client<MoveItMove>::SendGoalOptions();
  send_opts.goal_response_callback = [this, gh](auto gh_ptr) {
    if (!gh_ptr) {
      finalizeMoveIt(gh, rclcpp_action::ResultCode::ABORTED, "plan 层 moveit 服务不可用");
      return;
    }
    moveit_plan_gh_ = gh_ptr;
  };
  send_opts.feedback_callback = [gh](auto, const auto & fb) {
    auto out = std::make_shared<PlanMoveIt::Feedback>();
    out->phase = fb->phase;
    gh->publish_feedback(out);
  };
  send_opts.result_callback = [this, gh](const auto & wrapped) {
    const auto & res = wrapped.result;
    if (moveit_cancel_pending_ || wrapped.code == rclcpp_action::ResultCode::CANCELED) {
      finalizeMoveIt(gh, rclcpp_action::ResultCode::CANCELED, "已取消");
    } else if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      finalizeMoveIt(gh, rclcpp_action::ResultCode::SUCCEEDED,
                     (res && !res->message.empty()) ? res->message : "完成");
    } else {
      finalizeMoveIt(gh, rclcpp_action::ResultCode::ABORTED,
                     (res && !res->message.empty()) ? res->message : "机械臂执行失败");
    }
  };
  moveit_client_->async_send_goal(*mg, send_opts);
}

rclcpp_action::CancelResponse PlanClient::moveitOnCancel(std::shared_ptr<MoveItGh>) {
  RCLCPP_INFO(get_logger(), "取消机械臂目标");
  if (!moveit_active_gh_) return rclcpp_action::CancelResponse::REJECT;
  moveit_cancel_pending_ = true;
  moveit_deadline_ = std::chrono::steady_clock::now() + kCancelGrace;
  if (moveit_plan_gh_) moveit_client_->async_cancel_goal(moveit_plan_gh_);
  else moveit_client_->async_cancel_all_goals();
  auto fb = std::make_shared<PlanMoveIt::Feedback>();
  fb->phase = "取消中";
  moveit_active_gh_->publish_feedback(fb);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PlanClient::finalizeMoveIt(std::shared_ptr<MoveItGh> gh, rclcpp_action::ResultCode code,
                                const std::string & msg) {
  if (!moveit_active_gh_ || gh != moveit_active_gh_) return;
  moveit_active_gh_.reset();
  moveit_plan_gh_.reset();
  moveit_cancel_pending_ = false;

  auto result = std::make_shared<PlanMoveIt::Result>();
  result->success = (code == rclcpp_action::ResultCode::SUCCEEDED);
  result->message = msg;
  RCLCPP_INFO(get_logger(), "moveit finalize: %s (%s)", result->success ? "SUCCEEDED" : "NOT_SUCCESS",
              msg.c_str());
  try {
    if (code == rclcpp_action::ResultCode::SUCCEEDED) gh->succeed(result);
    else if (code == rclcpp_action::ResultCode::CANCELED) gh->canceled(result);
    else gh->abort(result);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "moveit finalize 异常（目标可能已被客户端断开移除）: %s", e.what());
  }
}

// ── 看门狗 / 健康 ───────────────────────────────────────────────────
void PlanClient::onWatchdog() {
  const auto now = std::chrono::steady_clock::now();
  if (nav_active_gh_) {
    if (nav_cancel_pending_) {
      if (now >= nav_deadline_) {
        RCLCPP_WARN(get_logger(), "取消兜底：plan 层无响应，直接收尾 CANCELED");
        finalizeNav(nav_active_gh_, rclcpp_action::ResultCode::CANCELED, "canceled (fallback)");
      }
    } else if (now >= nav_deadline_) {
      RCLCPP_ERROR(get_logger(), "导航超时（>%llds），ABORT",
                   static_cast<long long>(kNavTimeout.count()));
      finalizeNav(nav_active_gh_, rclcpp_action::ResultCode::ABORTED, "导航超时");
    }
  }
  if (moveit_active_gh_) {
    if (moveit_cancel_pending_) {
      if (now >= moveit_deadline_) {
        RCLCPP_WARN(get_logger(), "取消兜底：plan 层无响应，直接收尾 CANCELED");
        finalizeMoveIt(moveit_active_gh_, rclcpp_action::ResultCode::CANCELED, "canceled (fallback)");
      }
    } else if (now >= moveit_deadline_) {
      RCLCPP_ERROR(get_logger(), "机械臂超时（>%llds），ABORT",
                   static_cast<long long>(kMoveItTimeout.count()));
      finalizeMoveIt(moveit_active_gh_, rclcpp_action::ResultCode::ABORTED, "机械臂执行超时");
    }
  }
}

std::string PlanClient::healthState() const {
  const bool nav_ok = nav_client_ && nav_client_->wait_for_action_server(std::chrono::seconds(0));
  const bool mit_ok =
      moveit_client_ && moveit_client_->wait_for_action_server(std::chrono::seconds(0));
  if (!nav_ok && !mit_ok) return "NO_PLAN_SERVERS";
  if (!nav_ok) return "NO_NAV_SERVER";
  if (!mit_ok) return "NO_MOVEIT_SERVER";
  return "OK";
}

void PlanClient::publishHealth() {
  std_msgs::msg::String msg;
  msg.data = healthState();
  health_pub_->publish(msg);
}

}  // namespace ylr1d_decision