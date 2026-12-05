// 仿真节点公共基类实现（ROS 绑定壳，见 sim_node_base.hpp）。
#include "ylr1d_algorithm/sim_node_base.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <string>

namespace ylr1d_algorithm {

namespace {

/// 调参值摘要（前 4 项 + 省略号），用于 set_param 成功日志。
std::string vector_summary(const Eigen::VectorXd & v) {
  std::string s;
  for (Eigen::Index i = 0; i < v.size() && i < 4; ++i) {
    if (i > 0) s += ", ";
    s += std::to_string(v[i]);
  }
  if (v.size() > 4) s += ", ...";
  return s;
}

}  // namespace

SimNodeBase::SimNodeBase(const std::string & node_name,
                         const std::string & group_name, double loop_hz,
                         const rclcpp::NodeOptions & options)
    : Node(node_name, options) {
  group_def_ = ylr1d_description::jointGroupFor(group_name);
  if (!group_def_) {
    RCLCPP_FATAL(get_logger(), "invalid group '%s'", group_name.c_str());
    throw std::runtime_error("invalid group: " + group_name);
  }
  is_position_ = group_def_->is_position;
  dt_ = 1.0 / loop_hz;
  desired_.setZero(static_cast<Eigen::Index>(group_def_->count));
  feedback_.setZero(static_cast<Eigen::Index>(group_def_->count));
  feedback_velocity_.setZero(static_cast<Eigen::Index>(group_def_->count));

  // 6 接口（算法层 ↔ 控制层）：input/feedback 订阅、output 发布、command 服务。
  // param/state 由派生节点按组类别发布（publish_params/publish_state 钩子）。
  const std::string base = "/ctrl/" + group_name;
  input_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      base + "/input", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
        input_callback(m);
      });
  feedback_sub_ = create_subscription<ylr1d_perception::msg::JointGroupEstimate>(
      base + "/feedback", 10,
      [this](const ylr1d_perception::msg::JointGroupEstimate::SharedPtr m) {
        feedback_callback(m);
      });
  output_pub_ =
      create_publisher<std_msgs::msg::Float64MultiArray>(base + "/output", 10);
  command_srv_ = create_service<ylr1d_algorithm::srv::ControllerCommand>(
      base + "/command",
      [this](const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
             std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res) {
        handle_command(req, res);
      });
  timer_ = create_wall_timer(std::chrono::duration<double>(dt_),
                             [this]() { update(); });
  // 参数/状态展示 10Hz（alg → 展示，只读）；控制计算走 update 100Hz。
  display_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                     [this]() { on_display_timer(); });
}

void SimNodeBase::input_callback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  if (msg->data.size() != group_def_->count) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "%s input size %zu != %zu, ignored", group_def_->name,
                         msg->data.size(), group_def_->count);
    return;
  }
  std::lock_guard<std::mutex> lk(mtx_);
  for (std::size_t i = 0; i < msg->data.size(); ++i) {
    // 非有限值清洗为 0（防御上游脏数据，与感知层 NaN→0 口径一致）。
    const double v = msg->data[i];
    desired_[static_cast<Eigen::Index>(i)] = std::isfinite(v) ? v : 0.0;
  }
  have_desired_ = true;
  last_input_ts_ = std::chrono::steady_clock::now();
}

void SimNodeBase::feedback_callback(
    const ylr1d_perception::msg::JointGroupEstimate::SharedPtr msg) {
  std::lock_guard<std::mutex> lk(mtx_);
  feedback_ = extract_estimate_group(*msg, *group_def_, is_position_);
  feedback_velocity_ = extract_estimate_velocity(*msg, *group_def_);
  last_feedback_ts_ = std::chrono::steady_clock::now();
}

void SimNodeBase::update() {
  std::lock_guard<std::mutex> lk(mtx_);
  try {
    if (!initialized_) {
      if (!have_desired_) {
        // 等首帧输入（纯控制器不依赖反馈首帧）；>5s 未到 → 告警（排障：算法层已起
        // 但控制层未转发 input，见 CLAUDE.md 陷阱 10）。
        const double wait = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start_time_).count();
        if (wait > 5.0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "%s waiting for first input (%.1fs)",
                               group_def_->name, wait);
        }
        return;
      }
      // 初始化：feedback 同步 = 首帧期望（误差 0，无瞬态）；D 项速度清零。
      feedback_ = desired_;
      feedback_velocity_.setZero(static_cast<Eigen::Index>(group_def_->count));
      controller_->initialize();
      initialized_ = true;
      RCLCPP_INFO(get_logger(), "%s initialized from first input",
                  group_def_->name);
    }

    // 纯控制器 → 输出 u → /ctrl/<组>/output → 控制层转发。
    // 位置组 D 项用反馈速度阻尼（A-lite 模型速度），速度组回退 compute。
    const Eigen::VectorXd u = controller_->compute_with_velocity(
        desired_, feedback_, feedback_velocity_, dt_);
    std_msgs::msg::Float64MultiArray output;
    output.data.reserve(static_cast<std::size_t>(u.size()));
    for (Eigen::Index i = 0; i < u.size(); ++i) {
      output.data.push_back(u[i]);
    }
    output_pub_->publish(output);

    // 输入断流告警（控制层 100Hz 转发 input，>500ms 未到即上游断流）。
    const double in_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_input_ts_).count();
    if (in_age > 0.5) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s input stale (%.1fs), computing with last desired",
                           group_def_->name, in_age);
    }
  } catch (const std::exception & e) {
    // 异常统一捕获：节点不崩，本次不发布输出（下游按断流/陈旧处理）。
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                          "%s update failed: %s", group_def_->name, e.what());
  }
}

void SimNodeBase::on_display_timer() {
  std::lock_guard<std::mutex> lk(mtx_);
  try {
    publish_params();
    publish_state();
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                          "%s display failed: %s", group_def_->name, e.what());
  }
}

void SimNodeBase::handle_command(
    const std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Request> req,
    std::shared_ptr<ylr1d_algorithm::srv::ControllerCommand::Response> res) {
  std::lock_guard<std::mutex> lk(mtx_);
  try {
    if (req->command == "get_param") {
      const Eigen::VectorXd v = controller_->get_param(req->key);
      res->values.assign(v.data(), v.data() + v.size());
      res->success = true;
      res->message = "";
    } else if (req->command == "set_param") {
      const Eigen::VectorXd v = req->values.empty()
          ? Eigen::VectorXd()
          : Eigen::Map<const Eigen::VectorXd>(
                req->values.data(), static_cast<Eigen::Index>(req->values.size()));
      controller_->set_param(req->key, v);
      res->success = true;
      res->message = "";
      RCLCPP_INFO(get_logger(), "%s set_param '%s' <- [%s]", group_def_->name,
                  req->key.c_str(), vector_summary(v).c_str());
    } else if (req->command == "get_state") {
      const Eigen::VectorXd v = controller_->get_state(req->key);
      res->values.assign(v.data(), v.data() + v.size());
      res->success = true;
      res->message = "";
    } else if (req->command == "set_state") {
      const Eigen::VectorXd v = req->values.empty()
          ? Eigen::VectorXd()
          : Eigen::Map<const Eigen::VectorXd>(
                req->values.data(), static_cast<Eigen::Index>(req->values.size()));
      controller_->set_state(req->key, v);
      res->success = true;
      res->message = "";
      RCLCPP_INFO(get_logger(), "%s set_state '%s'", group_def_->name,
                  req->key.c_str());
    } else if (req->command == "reset_state") {
      controller_->reset_state();
      res->success = true;
      res->message = "";
      RCLCPP_INFO(get_logger(), "%s reset_state", group_def_->name);
    } else if (req->command == "initialize") {
      controller_->initialize();
      res->success = true;
      res->message = "";
      RCLCPP_INFO(get_logger(), "%s initialize", group_def_->name);
    } else {
      res->success = false;
      res->message = "unknown command '" + req->command + "'";
      RCLCPP_WARN(get_logger(), "%s unknown command '%s'", group_def_->name,
                  req->command.c_str());
    }
  } catch (const std::exception & e) {
    res->success = false;
    res->message = e.what();
    RCLCPP_WARN(get_logger(), "%s command '%s' failed: %s", group_def_->name,
                req->command.c_str(), e.what());
  }
}

}  // namespace ylr1d_algorithm