// ChassisControlNode 实现：底盘两组（steering/wheels）采样保持/转发节点（声明见 chassis_control_node.hpp）。
#include "ylr1d_control/nodes/chassis_control_node.hpp"

#include "ylr1d_description/config/joint_config.hpp"

#include <chrono>
#include <future>
#include <vector>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <rclcpp/executors/single_threaded_executor.hpp>

namespace ylr1d_control {

// 秒数格式化：保留 1 位小数 + s（R6：原 substr(0,4) 对 ≥10s 会截出 "100." 之类残缺）。
inline std::string format_age_sec(double age) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1fs", age);
  return std::string(buf);
}

ChassisControlNode::ChassisControlNode(const rclcpp::NodeOptions & options)
    : Node("chassis_control", options) {
  double loop_hz = declare_parameter("loop_hz", 100.0);
  // C4：非法值（0/负/NaN/超上限）直接作 dt 会导致 timer 周期异常，回退默认。
  if (!(loop_hz > 0.0 && loop_hz <= 1000.0)) {
    RCLCPP_WARN(get_logger(), "invalid loop_hz %.3f, fallback to 100.0", loop_hz);
    loop_hz = 100.0;
  }
  dt_ = 1.0 / loop_hz;

  // R3（B2）：调参客户端用独立节点 + 专用 executor（handle_command 内 spin 用），
  // 不占用主 executor 回调线程，避免嵌套 spin；从而可同步拿到真实聚合结果。
  cmd_node_ = std::make_shared<rclcpp::Node>(std::string(get_name()) + "_command_clients");
  cmd_exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  cmd_exec_->add_node(cmd_node_);

  // 两组：steering(位置接口) + wheels(速度接口)（组定义来自 ylr1d_description joint_config.hpp）
  constexpr const char * kGroups[2] = {"steering", "wheels"};
  for (size_t g = 0; g < 2; ++g) {
    const auto * def = ylr1d_description::jointGroupFor(kGroups[g]);
    if (!def) {
      RCLCPP_FATAL(get_logger(), "unknown group '%s'", kGroups[g]);
      throw std::runtime_error("invalid control group");
    }
    groups_[g].setup(def, this);
    output_subs_[g] = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/ctrl/" + std::string(kGroups[g]) + "/output", 10,
        [this, g](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          groups_[g].on_output(*msg);
        });
    // 算法层组级调参客户端（/ctrl/<组>/command），聚合入口路由到此。
    cmd_clients_[g] = cmd_node_->create_client<ylr1d_algorithm::srv::ControllerCommand>(
        "/ctrl/" + std::string(kGroups[g]) + "/command");
  }

  desired_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "desired_joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { desired_callback(msg); });

  // 闭环反馈源：感知层全量估计（/perception/joint_state），按组提取回发 /ctrl/<组>/feedback。
  perception_sub_ = create_subscription<ylr1d_perception::msg::JointStateEstimate>(
      "/perception/joint_state", 10,
      [this](const ylr1d_perception::msg::JointStateEstimate::SharedPtr msg) {
        for (auto & g : groups_) g.on_perception(*msg);
      });

  // 聚合入口：/control/chassis_control/command（{group,command,key,values} → 路由到组客户端）。
  cmd_srv_ = create_service<ylr1d_algorithm::srv::ControllerCommand>(
      "/control/" + std::string(get_name()) + "/command",
      [this](const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
             std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res) {
        handle_command(req, res);
      });

  sim_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("simulated_chassis_states", 10);

  timer_ = create_wall_timer(std::chrono::duration<double>(dt_),
                             [this]() { update(); });

  // X1：健康话题 /health/chassis_control，周期发布本节点降级/断流状态供 monitor 展示。
  health_pub_ = create_publisher<std_msgs::msg::String>("/health/" + std::string(get_name()), 10);
  health_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                    [this]() { publish_health(); });

  RCLCPP_INFO(get_logger(),
              "chassis_control (sampler/forwarder) started (%.1f Hz, steering + wheels)",
              loop_hz);
}

void ChassisControlNode::desired_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  for (auto & g : groups_) g.set_desired(*msg);
}

void ChassisControlNode::handle_command(
    const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
    std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res) {
  // R3（B2）+ P1-5：聚合调参——先向全部目标组并行发送，再统一等待（总超时 2s，
  // 代替逐组 2s×N 串行，避免调参期间最长 6s 阻塞主 executor 导致 /plant cmd 断流急停）。
  struct Pending {
    std::size_t g;
    std::shared_future<std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response>> fut;
  };
  std::vector<Pending> pending;
  size_t routed = 0;
  for (size_t g = 0; g < groups_.size(); ++g) {
    if (!req->group.empty() && req->group != groups_[g].name()) continue;
    ++routed;
    auto r = std::make_shared<ylr1d_algorithm::srv::ControllerCommand::Request>(*req);
    pending.push_back({g, cmd_clients_[g]->async_send_request(r).future});
  }
  if (routed == 0) {
    res->success = false;
    res->message = "unknown group '" + req->group + "'";
    return;
  }
  std::string failures;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  for (const auto & p : pending) {
    const auto remaining = deadline - std::chrono::steady_clock::now();
    const auto status = cmd_exec_->spin_until_future_complete(p.fut, remaining);
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      if (!failures.empty()) failures += "; ";
      failures += std::string(groups_[p.g].name()) + ":timeout";
      continue;
    }
    const auto resp = p.fut.get();
    if (!resp || !resp->success) {
      if (!failures.empty()) failures += "; ";
      failures += std::string(groups_[p.g].name()) + ":" + (resp ? resp->message : "no response");
    }
  }
  res->success = failures.empty();
  res->message = failures.empty()
      ? "ok (" + std::to_string(routed) + " group(s))"
      : "failed: " + failures;
  if (res->success) {
    RCLCPP_INFO(get_logger(), "command '%s' key='%s' -> %s", req->command.c_str(),
                req->key.c_str(), res->message.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "command '%s' key='%s' failed: %s", req->command.c_str(),
                req->key.c_str(), res->message.c_str());
  }
}

void ChassisControlNode::update() {
  for (auto & g : groups_) g.publish(dt_);

  // 鲁棒性告警聚合：RCLCPP_WARN_THROTTLE 是 per-logger 全局节流，多组各自告警会
  // 互相吞掉信息，故在节点层统一汇总所有组状态后打一条。
  std::string stale, no_down;
  for (auto & g : groups_) {
    if (g.output_stale()) {
      if (!stale.empty()) stale += ", ";
      stale += std::string(g.name()) + "(" +
               format_age_sec(g.output_age_seconds()) + ")";  // 秒数保留 1 位小数
    } else if (g.have_output() && !g.plant_cmd_has_subscribers()) {
      if (!no_down.empty()) no_down += ", ";
      no_down += g.name();
    }
  }
  if (!stale.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "algorithm output stale: %s (stop forwarding, plant e-stop)",
                         stale.c_str());
  }
  if (!no_down.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "plant sim not subscribed: %s (skip output)", no_down.c_str());
  }
  // 降级 → 恢复状态沿日志（告警只有进入没有退出，缺"已恢复"信号）
  const bool degraded = !stale.empty() || !no_down.empty();
  if (degraded) {
    degraded_prev_ = true;
  } else if (degraded_prev_) {
    degraded_prev_ = false;
    RCLCPP_INFO(get_logger(), "output link recovered (forwarding resumed)");
  }

  auto state = sensor_msgs::msg::JointState();
  state.header.stamp = now();
  for (auto & g : groups_) g.fill_state_msg(state);
  sim_state_pub_->publish(state);
}

std::string ChassisControlNode::health_state() {
  // 与 update() 告警同源的降级判定，但输出为结构化状态字符串：
  //   STALE:g1,g2           算法层输出断流（停止转发，仿真组件急停已生效）
  //   NO_CMD_SUB:g1,g2      输出新鲜但仿真组件（/plant/<组>/cmd）无人订阅
  //   OK                    全部组正常（期望/反馈/输出链路就绪）
  //   AWAITING_ACCEL        尚未收到算法层输出（算法层未起）
  std::string stale, no_down;
  for (auto & g : groups_) {
    if (g.output_stale()) {
      if (!stale.empty()) stale += ",";
      stale += std::string(g.name()) + "(" +
               format_age_sec(g.output_age_seconds()) + ")";  // 秒数保留 1 位小数
    } else if (g.have_output() && !g.plant_cmd_has_subscribers()) {
      if (!no_down.empty()) no_down += ",";
      no_down += g.name();
    }
  }
  if (!stale.empty()) return "STALE:" + stale;
  if (!no_down.empty()) return "NO_CMD_SUB:" + no_down;
  for (const auto & g : groups_) {
    if (!g.have_output()) return "AWAITING_ACCEL";
  }
  return "OK";
}

void ChassisControlNode::publish_health() {
  auto msg = std_msgs::msg::String();
  msg.data = health_state();
  health_pub_->publish(msg);
}

}  // namespace ylr1d_control
