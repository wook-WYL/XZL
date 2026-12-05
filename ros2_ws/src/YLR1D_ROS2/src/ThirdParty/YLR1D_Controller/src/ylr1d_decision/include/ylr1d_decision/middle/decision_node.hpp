// ylr1d_decision 中层 —— decision：通用 BT 引擎节点（v3）
//   一个节点处理任何任务：任务 = bt_xml/*.xml（节点类型注册即用），换任务 = 换 XML。
//   对外：/decision/run（action，顶层 -> 中层）；/decision/status + /decision/health。
//   执行：/decision/run 接受 -> 加载 BT XML -> tick 线程 tickRootWhileRunning；
//         叶子节点经 /decision/plan/*（内部 action）调用下层 plan_client。
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "behaviortree_cpp_v3/behavior_tree.h"
#include "behaviortree_cpp_v3/blackboard.h"
#include "behaviortree_cpp_v3/bt_factory.h"

#include <ylr1d_decision/action/run_task.hpp>

#include "ylr1d_decision/middle/bt_nodes.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace ylr1d_decision {

class DecisionNode : public rclcpp::Node {
public:
  explicit DecisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DecisionNode() override;

private:
  using RunTask = ylr1d_decision::action::RunTask;
  using PlanNavigate = ylr1d_decision::action::PlanNavigate;
  using PlanMoveIt = ylr1d_decision::action::PlanMoveIt;
  using RunGh = rclcpp_action::ServerGoalHandle<RunTask>;

  rclcpp_action::GoalResponse runOnGoal(const rclcpp_action::GoalUUID &,
                                        std::shared_ptr<const RunTask::Goal> goal);
  void runOnAccepted(std::shared_ptr<RunGh> gh);
  rclcpp_action::CancelResponse runOnCancel(std::shared_ptr<RunGh> gh);
  void finalizeRun(rclcpp_action::ResultCode code, const std::string & msg);
  void tickLoop(std::shared_ptr<RunGh> gh, const std::string & xml_path);
  void applyArgs(const std::string & task, const std::vector<double> & args);
  void publishStatus(const std::string & s);
  void publishHealth();

  rclcpp_action::Server<RunTask>::SharedPtr run_srv_;
  rclcpp_action::Client<PlanNavigate>::SharedPtr plan_nav_client_;
  rclcpp_action::Client<PlanMoveIt>::SharedPtr plan_moveit_client_;

  tf2_ros::Buffer tf_buffer_{get_clock()};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::shared_ptr<BtContext> ctx_;
  std::unique_ptr<BT::BehaviorTreeFactory> factory_;
  BT::Tree tree_;
  std::thread tick_thread_;
  std::atomic<bool> cancel_requested_{false};
  std::shared_ptr<RunGh> active_gh_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace ylr1d_decision