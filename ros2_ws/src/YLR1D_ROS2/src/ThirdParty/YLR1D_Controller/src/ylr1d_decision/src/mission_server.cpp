#include "ylr1d_decision/top/mission_server.hpp"

#include <memory>
#include <utility>

namespace ylr1d_decision {

MissionServer::MissionServer(const rclcpp::NodeOptions & options) : Node("mission_server", options) {
  run_client_ = rclcpp_action::create_client<RunTask>(this, "/decision/run");
  mission_srv_ = rclcpp_action::create_server<Mission>(
      this, "decision/mission",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Mission::Goal> goal) {
        return missionOnGoal(uuid, goal);
      },
      [this](std::shared_ptr<MissionGh> gh) { return missionOnCancel(gh); },
      [this](std::shared_ptr<MissionGh> gh) { missionOnAccepted(gh); });
  RCLCPP_INFO(get_logger(), "mission_server ready: /decision/mission (action) -> /decision/run");
}

rclcpp_action::GoalResponse MissionServer::missionOnGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Mission::Goal> goal) {
  if (active_gh_) {
    RCLCPP_WARN(get_logger(), "REJECT 任务：忙碌（已有任务执行中）");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->task.empty()) {
    RCLCPP_WARN(get_logger(), "REJECT 任务：task 为空");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void MissionServer::missionOnAccepted(std::shared_ptr<MissionGh> gh) {
  active_gh_ = gh;

  auto run_goal = std::make_shared<RunTask::Goal>();
  run_goal->task = gh->get_goal()->task;
  run_goal->args = gh->get_goal()->args;

  auto opts = rclcpp_action::Client<RunTask>::SendGoalOptions();
  opts.goal_response_callback = [this, gh](auto gh_ptr) {
    if (!gh_ptr) {
      finalizeMission(gh, rclcpp_action::ResultCode::ABORTED, 1, "中层 /decision/run 不可用");
      return;
    }
    active_run_gh_ = gh_ptr;
  };
  opts.feedback_callback = [gh](auto, const auto & fb) {
    auto mfb = std::make_shared<Mission::Feedback>();
    mfb->phase = fb->phase;
    mfb->progress = fb->progress;
    gh->publish_feedback(mfb);
  };
  opts.result_callback = [this, gh](const auto & wrapped) {
    const auto & res = wrapped.result;
    int8_t outcome = 1;  // 失败
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) outcome = 0;
    else if (wrapped.code == rclcpp_action::ResultCode::CANCELED) outcome = 2;
    else if (wrapped.code == rclcpp_action::ResultCode::ABORTED) outcome = 3;
    finalizeMission(gh, wrapped.code, outcome, res ? res->message : "");
  };
  run_client_->async_send_goal(*run_goal, opts);
}

rclcpp_action::CancelResponse MissionServer::missionOnCancel(std::shared_ptr<MissionGh>) {
  RCLCPP_INFO(get_logger(), "取消任务（转发中层）");
  if (!active_gh_) return rclcpp_action::CancelResponse::REJECT;
  if (active_run_gh_) run_client_->async_cancel_goal(active_run_gh_);
  else run_client_->async_cancel_all_goals();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MissionServer::finalizeMission(std::shared_ptr<MissionGh> gh, rclcpp_action::ResultCode code,
                                    int8_t outcome, const std::string & msg) {
  if (!active_gh_ || gh != active_gh_) return;
  active_gh_.reset();
  active_run_gh_.reset();

  auto result = std::make_shared<Mission::Result>();
  result->outcome = outcome;
  result->message = msg;
  RCLCPP_INFO(get_logger(), "mission finalize: outcome=%d (%s)", static_cast<int>(outcome),
              msg.c_str());
  try {
    if (code == rclcpp_action::ResultCode::SUCCEEDED) gh->succeed(result);
    else if (code == rclcpp_action::ResultCode::CANCELED) gh->canceled(result);
    else gh->abort(result);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "mission finalize 异常: %s", e.what());
  }
}

}  // namespace ylr1d_decision