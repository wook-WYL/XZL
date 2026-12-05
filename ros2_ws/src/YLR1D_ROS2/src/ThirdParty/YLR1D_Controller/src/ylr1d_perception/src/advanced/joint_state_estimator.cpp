// joint_state_estimator —— 关节状态估计节点。
//
// 订阅 /perception_self/sensors/joint_states（感知层 joint_state_receiver 清洗后的全量
// 关节状态，100Hz），输出 5 组部位（steering/wheels/torso/left_arm/right_arm）的位置/
// 速度/加速度到内部 /perception_self/joint_state（ylr1d_perception/msg/JointStateEstimate，
// 对外 /perception/joint_state 由分发层 control_feedback_guard 核查后发布）。
//
// 分组与关节名取 ylr1d_description 单一来源 joint_config.hpp（kJointGroups）。
// - torso / left_arm / right_arm（位置型机械臂组）：每个关节用跟踪微分器（TD）
//   估计速度、加速度（TD1 位置→速度，TD2 速度→加速度，级联平滑）；
// - steering / wheels（底座组）：位置/速度从输入直接透传，加速度暂为 0。
//
// 独立可执行（含 main）。TD 参数 td.r1 / td.r2 运行期可调（ros2 param set 立即重配全部 TD）。
#include "ylr1d_perception/config/sensor_topics.hpp"
#include "ylr1d_perception/estimator/tracking_differentiator.hpp"
#include "ylr1d_perception/msg/joint_group_estimate.hpp"
#include "ylr1d_perception/msg/joint_state_estimate.hpp"
#include "ylr1d_description/config/joint_config.hpp"

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

namespace ylr1d_perception {

namespace {
using Clock = std::chrono::steady_clock;

/// 从 JointState 按关节名取 position / velocity。找到且值有限 → true 并写出；
/// 未命中 / NaN → false（调用方保持原值；等长 + 名齐全由 joint_state_receiver 保证，
/// 此处为兜底防御，缺名不得静默当 0——B2-R2）。
bool sample(const sensor_msgs::msg::JointState & m, const std::string & name,
            bool want_velocity, double & out) {
  const auto & names = m.name;
  const auto & vals = want_velocity ? m.velocity : m.position;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (names[i] == name) {
      if (i >= vals.size()) return false;
      const double v = vals[i];
      if (!std::isfinite(v)) return false;
      out = v;
      return true;
    }
  }
  return false;
}
}  // namespace

class JointStateEstimator : public rclcpp::Node {
public:
  JointStateEstimator() : Node("joint_state_estimator") {
    r1_ = declare_parameter("td.r1", 50.0);    // 速度 TD 跟踪速度因子
    r2_ = declare_parameter("td.r2", 100.0);   // 加速度 TD 跟踪速度因子

    groups_.reserve(ylr1d_description::kJointGroupCount);
    for (const auto & g : ylr1d_description::kJointGroups) {
      GroupState gs;
      gs.name = g.name;
      // 底座组（steering/wheels）不估，透传；机械臂组（torso/left/right_arm）用 TD。
      gs.is_td = std::string(g.name) != "steering" && std::string(g.name) != "wheels";
      gs.joint_names.assign(g.joints, g.joints + g.count);
      gs.position.assign(g.count, 0.0);
      gs.velocity.assign(g.count, 0.0);
      gs.acceleration.assign(g.count, 0.0);
      gs.vel_td.resize(g.count);
      gs.acc_td.resize(g.count);
      for (auto & td : gs.vel_td) td.configure(r1_);   // 速度 TD：td.r1
      for (auto & td : gs.acc_td) td.configure(r2_);   // 加速度 TD：td.r2
      groups_.push_back(std::move(gs));
    }

    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/perception_self/sensors/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr m) { onJointStates(m); });
    pub_ = create_publisher<msg::JointStateEstimate>(kEstimateSelfTopic, 10);
    // td.r1/td.r2 运行期可调：set 回调校验后立即重配全部 TD（原实现仅构造时一次性
    // configure，ros2 param set 只改参数服务器值、不生效——README 承诺落空）。
    // 句柄存成员（warn_unused_result；保持注册生命周期可移除）。
    on_set_params_cb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params) {
          auto result = rcl_interfaces::msg::SetParametersResult();
          result.successful = true;
          for (const auto & p : params) {
            const std::string & n = p.get_name();
            if (n != "td.r1" && n != "td.r2") continue;
            double v = 0.0;
            if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
              v = p.as_double();
            } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
              v = static_cast<double>(p.as_int());
            } else {
              result.successful = false;
              result.reason = n + " must be a number";
              break;
            }
            if (!(v > 0.0) || !std::isfinite(v)) {
              result.successful = false;
              result.reason = n + " must be finite and > 0";
              break;
            }
            if (n == "td.r1") {
              r1_ = v;
              for (auto & gs : groups_) {
                for (auto & td : gs.vel_td) td.configure(r1_);
              }
            } else {
              r2_ = v;
              for (auto & gs : groups_) {
                for (auto & td : gs.acc_td) td.configure(r2_);
              }
            }
            RCLCPP_INFO(get_logger(), "td param '%s' set to %.1f", n.c_str(), v);
          }
          return result;
        });
    RCLCPP_INFO(get_logger(), "joint_state_estimator ready: %zu groups -> %s",
                groups_.size(), kEstimateSelfTopic);
  }

private:
  struct GroupState {
    std::string name;
    bool is_td;
    std::vector<std::string> joint_names;
    std::vector<double> position;
    std::vector<double> velocity;
    std::vector<double> acceleration;
    std::vector<TrackingDifferentiator> vel_td;   // 位置 → 速度
    std::vector<TrackingDifferentiator> acc_td;   // 速度 → 加速度
  };

  void onJointStates(const sensor_msgs::msg::JointState::SharedPtr m) {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - last_time_).count();
    last_time_ = now;

    for (auto & gs : groups_) {
      for (std::size_t j = 0; j < gs.joint_names.size(); ++j) {
        double pos = 0.0;
        if (!sample(*m, gs.joint_names[j], false, pos)) continue;  // 缺名/NaN：本关节保持上帧
        if (gs.is_td) {
          if (first_) {
            // 首帧：TD 直接跟踪当前位置，避免起步瞬态。
            gs.vel_td[j].reset(pos);
            gs.acc_td[j].reset(0.0);
          } else if (dt > 0.0) {
            const double v = gs.vel_td[j].update(pos, dt);
            gs.acc_td[j].update(v, dt);
          }
          gs.position[j] = pos;
          gs.velocity[j] = gs.vel_td[j].velocity();
          gs.acceleration[j] = gs.acc_td[j].velocity();
        } else {
          // 底座组：位置/速度透传，加速度暂为 0。
          gs.position[j] = pos;
          double vel = 0.0;
          if (sample(*m, gs.joint_names[j], true, vel)) gs.velocity[j] = vel;
          gs.acceleration[j] = 0.0;
        }
      }
    }
    first_ = false;

    auto out = msg::JointStateEstimate();
    out.stamp = this->now();  // 局部变量 now 是 steady_clock 时刻，需显式 this->
    out.groups.reserve(groups_.size());
    for (const auto & gs : groups_) {
      msg::JointGroupEstimate g;
      g.group_name = gs.name;
      g.joint_names = gs.joint_names;
      g.position = gs.position;
      g.velocity = gs.velocity;
      g.acceleration = gs.acceleration;
      out.groups.push_back(g);
    }
    pub_->publish(out);
  }

  double r1_{50.0};
  double r2_{100.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_cb_;
  std::vector<GroupState> groups_;
  Clock::time_point last_time_{Clock::now()};
  bool first_{true};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<msg::JointStateEstimate>::SharedPtr pub_;
};

}  // namespace ylr1d_perception

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::JointStateEstimator>());
  rclcpp::shutdown();
  return 0;
}
