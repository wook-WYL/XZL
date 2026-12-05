#ifndef YLR1D_CONTROL__GROUPS__GROUP_FORWARDER_HPP_
#define YLR1D_CONTROL__GROUPS__GROUP_FORWARDER_HPP_

#include "ylr1d_control/predictor/model_predictor.hpp"
#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_perception/msg/joint_group_estimate.hpp"
#include "ylr1d_perception/msg/joint_state_estimate.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <string>
#include <vector>

namespace ylr1d_control {

/// 控制层转发器：管理一组关节的「期望/输出采样保持 + 模型预测反馈 + 命令转发」。
/// 组合持有 A-lite 模型预测器（独立纯算法类 `ModelPredictor`，见 predictor/ 与控制层
/// README 6.7）：
///   - 组期望（/desired_joint_states 采样保持）→ /ctrl/<组>/input
///   - 算法层输出（/ctrl/<组>/output 采样保持）→ /plant/<组>/cmd（断流不转发 → 物理层急停）
///   - 反馈 = 模型状态（100Hz 积分 + 感知层测量（p,v）互补校正）→ /ctrl/<组>/feedback
/// 组定义（关节名/类型/限位）来自 ylr1d_description/config/joint_config.hpp（单一来源）。
class GroupForwarder {
public:
  GroupForwarder() = default;

  /// @param def  组定义（ylr1d_description kJointGroups 之一）
  void setup(const ylr1d_description::JointGroupDef * def, rclcpp::Node * node);

  /// 从全量期望 JointState 提取本组期望（采样保持）。
  void set_desired(const sensor_msgs::msg::JointState & msg);

  /// 采样保持本组算法层输出（Float64MultiArray，u 数组）。
  void on_output(const std_msgs::msg::Float64MultiArray & msg);

  /// 从感知层全量估计提取本组反馈（位置/速度/加速度，未命中或 NaN → 0），
  /// 并交给模型预测器校正（A-lite：(p,v) 独立互补校正，首帧 initialize 后续 correct）。
  void on_perception(const ylr1d_perception::msg::JointStateEstimate & msg);

  /// 周期发布（控制层 100Hz，dt = 控制周期）：先推进模型预测器（用算法层输出 u 积分），
  /// 再发组期望 /ctrl/<组>/input、组反馈 /ctrl/<组>/feedback（模型状态）、
  /// 输出转发 /plant/<组>/cmd（断流则不发布 → 物理层仿真组件急停）。
  void publish(double dt);

  /// 填充本组状态到调试话题（simulated_*_states，显示感知层位置）。
  void fill_state_msg(sensor_msgs::msg::JointState & msg) const;

  bool have_output() const { return have_output_; }

  /// 算法层输出是否新鲜（距最后收到 < STALE_TIMEOUT）。false = 算法层断流。
  bool output_fresh() const;

  /// 距最后收到算法层输出的秒数（未收到过返回 -1）。
  double output_age_seconds() const;

  /// 断流状态：曾经收到过 output 但现在超时（用于告警/健康上报）。
  bool output_stale() const { return have_output_ && !output_fresh(); }

  /// 组名（steering / wheels / torso / left_arm / right_arm）。
  const char * name() const { return def_ ? def_->name : ""; }

  /// /plant/<组>/cmd 是否已有订阅者（无订阅时输出不应下发，仿真组件未就绪）。
  bool plant_cmd_has_subscribers() const {
    return plant_cmd_pub_ && plant_cmd_pub_->get_subscription_count() > 0;
  }

private:
  const ylr1d_description::JointGroupDef * def_{nullptr};
  rclcpp::Node * node_{nullptr};
  std::vector<double> desired_;
  std::vector<double> output_;
  // 感知层测量采样保持（HMI 展示源 fill_state_msg 用；guard 已保证数值有限等长）。
  std::vector<double> feedback_pos_;
  std::vector<double> feedback_vel_;
  std::vector<double> feedback_acc_;
  // ── A-lite 模型预测器（独立纯算法类，feedback 主源，见 predictor/model_predictor.hpp）──
  ModelPredictor predictor_;
  bool have_output_{false};
  bool have_feedback_{false};
  std::chrono::steady_clock::time_point last_output_ts_{};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr input_pub_;
  rclcpp::Publisher<ylr1d_perception::msg::JointGroupEstimate>::SharedPtr feedback_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr plant_cmd_pub_;
};

}  // namespace ylr1d_control

#endif  // YLR1D_CONTROL__GROUPS__GROUP_FORWARDER_HPP_
