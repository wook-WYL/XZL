#include "ylr1d_decision/middle/decision_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <chrono>
#include <filesystem>
#include <memory>
#include <utility>

namespace ylr1d_decision {

DecisionNode::DecisionNode(const rclcpp::NodeOptions & options) : Node("decision", options) {
  // 内部 action client -> 下层 plan_client
  plan_nav_client_ = rclcpp_action::create_client<PlanNavigate>(this, "decision/plan/navigate");
  plan_moveit_client_ = rclcpp_action::create_client<PlanMoveIt>(this, "decision/plan/moveit");
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_, this, false);
  // BT tick 线程会带超时查 TF：须给 Buffer 专用线程（否则 lookupTransform 带 timeout 必超时）
  tf_buffer_.setUsingDedicatedThread(true);

  // BT 上下文 + 节点注册（注入下层 client 与 TF）
  ctx_ = std::make_shared<BtContext>();
  ctx_->node = this;
  ctx_->plan_nav = plan_nav_client_;
  ctx_->plan_moveit = plan_moveit_client_;
  ctx_->tf = &tf_buffer_;

  factory_ = std::make_unique<BT::BehaviorTreeFactory>();
  factory_->registerBuilder<NavigateToPoseNode>(
      "NavigateToPose", [ctx = ctx_](const std::string & name, const BT::NodeConfiguration & cfg) {
        return std::make_unique<NavigateToPoseNode>(name, cfg, ctx);
      });
  factory_->registerBuilder<MoveItMoveNode>(
      "MoveItMove", [ctx = ctx_](const std::string & name, const BT::NodeConfiguration & cfg) {
        return std::make_unique<MoveItMoveNode>(name, cfg, ctx);
      });
  factory_->registerBuilder<TorsoAimNode>(
      "TorsoAim", [ctx = ctx_](const std::string & name, const BT::NodeConfiguration & cfg) {
        return std::make_unique<TorsoAimNode>(name, cfg, ctx);
      });

  // 对外 action：顶层 -> 中层
  run_srv_ = rclcpp_action::create_server<RunTask>(
      this, "decision/run",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const RunTask::Goal> goal) {
        return runOnGoal(uuid, goal);
      },
      [this](std::shared_ptr<RunGh> gh) { return runOnCancel(gh); },
      [this](std::shared_ptr<RunGh> gh) { runOnAccepted(gh); });

  status_pub_ = create_publisher<std_msgs::msg::String>("decision/status", 10);
  health_pub_ = create_publisher<std_msgs::msg::String>("decision/health", 10);
  health_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { publishHealth(); });

  RCLCPP_INFO(get_logger(),
              "decision ready: /decision/run (action) -> BT 引擎（bt_xml/*.xml）"
              "-> /decision/plan/{navigate,moveit}");
}

DecisionNode::~DecisionNode() {
  if (tick_thread_.joinable()) {
    tree_.haltTree();
    tick_thread_.join();
  }
}

rclcpp_action::GoalResponse DecisionNode::runOnGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const RunTask::Goal> goal) {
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

void DecisionNode::runOnAccepted(std::shared_ptr<RunGh> gh) {
  active_gh_ = gh;
  cancel_requested_ = false;

  const auto & goal = gh->get_goal();
  std::string task = goal->task;
  if (task.size() < 4 || task.substr(task.size() - 4) != ".xml") task += ".xml";
  std::string xml_path;
  try {
    const std::string share =
        ament_index_cpp::get_package_share_directory("ylr1d_decision");
    xml_path = share + "/bt_xml/" + task;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "找不到包目录: %s", e.what());
    finalizeRun(rclcpp_action::ResultCode::ABORTED, "包目录不可用");
    return;
  }
  if (!std::filesystem::exists(xml_path)) {
    RCLCPP_ERROR(get_logger(), "任务 XML 不存在: %s", xml_path.c_str());
    finalizeRun(rclcpp_action::ResultCode::ABORTED, "任务 XML 不存在: " + task);
    return;
  }

  auto fb = std::make_shared<RunTask::Feedback>();
  fb->phase = "加载任务树: " + task;
  fb->progress = 0.0f;
  gh->publish_feedback(fb);
  publishStatus("已接受: " + task);

  if (tick_thread_.joinable()) tick_thread_.join();
  tick_thread_ = std::thread([this, gh, xml_path]() { tickLoop(gh, xml_path); });
}

void DecisionNode::tickLoop(std::shared_ptr<RunGh> gh, const std::string & xml_path) {
  try {
    tree_ = factory_->createTreeFromFile(xml_path);
    applyArgs(gh->get_goal()->task, gh->get_goal()->args);

    auto fb = std::make_shared<RunTask::Feedback>();
    fb->phase = "执行中";
    fb->progress = 0.5f;
    gh->publish_feedback(fb);
    publishStatus("执行中: " + gh->get_goal()->task);

    const BT::NodeStatus st = tree_.tickRootWhileRunning(std::chrono::milliseconds(20));

    if (cancel_requested_) {
      finalizeRun(rclcpp_action::ResultCode::CANCELED, "canceled by client");
    } else if (st == BT::NodeStatus::SUCCESS) {
      finalizeRun(rclcpp_action::ResultCode::SUCCEEDED, "完成");
    } else {
      finalizeRun(rclcpp_action::ResultCode::ABORTED, "任务失败");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "tickLoop 异常: %s", e.what());
    finalizeRun(rclcpp_action::ResultCode::ABORTED, e.what());
  }
}

void DecisionNode::applyArgs(const std::string & task, const std::vector<double> & args) {
  // 默认值（任务模板），args 覆盖
  if (task.find("torso_aim") != std::string::npos) {
    double ax = 0.5, ay = 0.0, az = 0.8;  // 默认瞄准点（map 系，可达锥内：前方 ~0.5m、相机高度）
    if (args.size() > 0) ax = args[0];
    if (args.size() > 1) ay = args[1];
    if (args.size() > 2) az = args[2];
    auto bb = tree_.rootBlackboard();
    bb->set("aim_x", ax); bb->set("aim_y", ay); bb->set("aim_z", az);
    RCLCPP_INFO(get_logger(), "torso_aim 参数: aim=(%.3f,%.3f,%.3f) (map 系)", ax, ay, az);
  } else if (task.find("arm_move") != std::string::npos) {
    double part = 1.0, dx = 0.1, dy = 0.0, dz = 0.1, droll = 0.0, dpitch = 0.0, dyaw = 0.0;
    if (args.size() > 0) part = args[0];
    if (args.size() > 1) dx = args[1];
    if (args.size() > 2) dy = args[2];
    if (args.size() > 3) dz = args[3];
    if (args.size() > 4) droll = args[4];
    if (args.size() > 5) dpitch = args[5];
    if (args.size() > 6) dyaw = args[6];
    auto bb = tree_.rootBlackboard();
    bb->set("part", static_cast<int>(part));
    bb->set("dx", dx); bb->set("dy", dy); bb->set("dz", dz);
    bb->set("droll", droll); bb->set("dpitch", dpitch); bb->set("dyaw", dyaw);
    RCLCPP_INFO(get_logger(), "arm_move 参数: part=%d dx=%.3f dy=%.3f dz=%.3f rpy=(%.3f,%.3f,%.3f)",
                static_cast<int>(part), dx, dy, dz, droll, dpitch, dyaw);
  } else {  // base_move（默认）
    double dx = 0.5, dy = 0.0, dtheta = 0.0;
    if (args.size() > 0) dx = args[0];
    if (args.size() > 1) dy = args[1];
    if (args.size() > 2) dtheta = args[2];
    auto bb = tree_.rootBlackboard();
    bb->set("dx", dx); bb->set("dy", dy); bb->set("dtheta", dtheta);
    RCLCPP_INFO(get_logger(), "base_move 参数: dx=%.3f dy=%.3f dtheta=%.3f", dx, dy, dtheta);
  }
}

rclcpp_action::CancelResponse DecisionNode::runOnCancel(std::shared_ptr<RunGh>) {
  RCLCPP_INFO(get_logger(), "取消任务");
  if (!active_gh_) return rclcpp_action::CancelResponse::REJECT;
  cancel_requested_ = true;
  tree_.haltTree();  // 中断正在执行的 BT（叶子 halt -> 取消在途内部 action）
  return rclcpp_action::CancelResponse::ACCEPT;
}

void DecisionNode::finalizeRun(rclcpp_action::ResultCode code, const std::string & msg) {
  if (!active_gh_) return;
  auto gh = active_gh_;
  active_gh_.reset();
  cancel_requested_ = false;

  auto result = std::make_shared<RunTask::Result>();
  result->outcome = (code == rclcpp_action::ResultCode::SUCCEEDED) ? 0
                     : (code == rclcpp_action::ResultCode::CANCELED) ? 2 : 1;
  result->message = msg;
  publishStatus(std::string("结果: ") + ((code == rclcpp_action::ResultCode::SUCCEEDED) ? "成功" :
                (code == rclcpp_action::ResultCode::CANCELED) ? "取消" : "失败") +
                (msg.empty() ? "" : " (" + msg + ")"));
  RCLCPP_INFO(get_logger(), "run finalize: outcome=%d (%s)", static_cast<int>(result->outcome),
              msg.c_str());
  try {
    if (code == rclcpp_action::ResultCode::SUCCEEDED) gh->succeed(result);
    else if (code == rclcpp_action::ResultCode::CANCELED) gh->canceled(result);
    else gh->abort(result);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "run finalize 异常: %s", e.what());
  }
}

void DecisionNode::publishStatus(const std::string & s) {
  std_msgs::msg::String msg;
  msg.data = s;
  status_pub_->publish(msg);
}

void DecisionNode::publishHealth() {
  std_msgs::msg::String msg;
  if (plan_nav_client_ && plan_nav_client_->wait_for_action_server(std::chrono::seconds(0)) &&
      plan_moveit_client_ && plan_moveit_client_->wait_for_action_server(std::chrono::seconds(0))) {
    msg.data = active_gh_ ? "BUSY" : "OK";
  } else {
    msg.data = "NO_PLAN_CLIENT";
  }
  health_pub_->publish(msg);
}

}  // namespace ylr1d_decision