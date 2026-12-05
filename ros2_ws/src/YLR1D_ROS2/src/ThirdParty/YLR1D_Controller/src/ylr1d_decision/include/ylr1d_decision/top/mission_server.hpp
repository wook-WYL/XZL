// ylr1d_decision 顶层 —— mission_server（v3）
//   对外：/decision/mission（action，HMI / 测试入口）
//   转发：把 Mission goal（task + args）转发给中层 /decision/run（action client）
//   映射：feedback（phase/progress）、result（outcome/message）、cancel 传播
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <ylr1d_decision/action/mission.hpp>
#include <ylr1d_decision/action/run_task.hpp>

#include <memory>
#include <string>

namespace ylr1d_decision {

class MissionServer : public rclcpp::Node {
public:
  explicit MissionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Mission = ylr1d_decision::action::Mission;
  using RunTask = ylr1d_decision::action::RunTask;
  using MissionGh = rclcpp_action::ServerGoalHandle<Mission>;

  rclcpp_action::GoalResponse missionOnGoal(const rclcpp_action::GoalUUID &,
                                            std::shared_ptr<const Mission::Goal> goal);
  void missionOnAccepted(std::shared_ptr<MissionGh> gh);
  rclcpp_action::CancelResponse missionOnCancel(std::shared_ptr<MissionGh> gh);
  void finalizeMission(std::shared_ptr<MissionGh> gh, rclcpp_action::ResultCode code,
                       int8_t outcome, const std::string & msg);

  rclcpp_action::Server<Mission>::SharedPtr mission_srv_;
  rclcpp_action::Client<RunTask>::SharedPtr run_client_;
  std::shared_ptr<MissionGh> active_gh_;
  rclcpp_action::ClientGoalHandle<RunTask>::SharedPtr active_run_gh_;
};

}  // namespace ylr1d_decision