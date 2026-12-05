// GroupForwarder 实现：组级期望/输出采样保持 + A-lite 模型反馈 + /plant/<组>/cmd 转发（声明见 group_forwarder.hpp）。
#include "ylr1d_control/groups/group_forwarder.hpp"

#include <algorithm>
#include <cmath>

namespace ylr1d_control {

namespace {

/// 算法层输出（/ctrl/<组>/output）的新鲜度门限。超过该时长未收到新 output
/// 即视为算法层断流：停止向 /plant/<组>/cmd 转发（物理层仿真组件据此急停），
/// 并对健康上报置 STALE。0.5s ≈ 50 个 100Hz 周期，足够覆盖调度抖动。
constexpr auto kStaleTimeout = std::chrono::milliseconds(500);

/// 从 JointState 按关节名取 position（is_position=true）或 velocity 字段之一。
/// 找到返回 true 并写出值；消息中不含该关节名时返回 false（调用方保持原值，不清零）。
bool try_sample(const sensor_msgs::msg::JointState & msg, const std::string & name,
                bool is_position, double & out) {
  const auto & vec = is_position ? msg.position : msg.velocity;
  for (size_t i = 0; i < msg.name.size() && i < vec.size(); ++i) {
    if (msg.name[i] == name) {
      out = std::isnan(vec[i]) ? 0.0 : vec[i];
      return true;
    }
  }
  return false;
}

/// 从感知层单组估计按关节名取字段值；命中写值，未命中返回 false（调用方保持原值）。
/// guard（D3）已做维度/数值核查（NaN→0、数组等长），此处不再二次清洗。
bool sample_group(const ylr1d_perception::msg::JointGroupEstimate & msg,
                  const std::string & name, const std::vector<double> & vec,
                  double & out) {
  for (size_t i = 0; i < msg.joint_names.size() && i < vec.size(); ++i) {
    if (msg.joint_names[i] == name) {
      out = vec[i];
      return true;
    }
  }
  return false;
}

}  // namespace

void GroupForwarder::setup(const ylr1d_description::JointGroupDef * def,
                           rclcpp::Node * node) {
  def_ = def;
  node_ = node;
  desired_.assign(def_->count, 0.0);
  output_.assign(def_->count, 0.0);
  feedback_pos_.assign(def_->count, 0.0);
  feedback_vel_.assign(def_->count, 0.0);
  feedback_acc_.assign(def_->count, 0.0);
  // A-lite 模型预测器（独立纯算法类）：绑定组定义 → 内部建限位表 + 定维 + 归零，
  // 首帧感知层测量到达时初始化（predictor_.ready()）。
  predictor_.setup(def);
  const std::string base = "/ctrl/" + std::string(def_->name);
  // 期望 → 算法层输入（Float64MultiArray，值数组）；反馈 ← 感知层估计单组
  // （JointGroupEstimate）。算法层节点用首帧 input 初始化，反馈经感知层闭环。
  input_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(base + "/input", 10);
  feedback_pub_ = node->create_publisher<ylr1d_perception::msg::JointGroupEstimate>(
      base + "/feedback", 10);
  // 输出转发目标：物理层仿真组件（/plant/<组>/cmd）。*_controller/commands 由
  // 仿真组件（ylr1d_plant plant_sim）发布，控制层不再直接下发物理层命令。
  plant_cmd_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/plant/" + std::string(def_->name) + "/cmd", 10);
}

void GroupForwarder::set_desired(const sensor_msgs::msg::JointState & msg) {
  if (!def_) return;
  // 按名更新：只更新消息中出现的关节，未出现的保持当前值不变
  // （translate 按 action 局部发布，只有这样才能让非动作关节保持，否则被清 0）。
  for (size_t i = 0; i < def_->count; ++i) {
    double v;
    if (try_sample(msg, def_->joints[i], def_->is_position, v)) {
      desired_[i] = v;
    }
  }
}

void GroupForwarder::on_output(const std_msgs::msg::Float64MultiArray & msg) {
  if (!def_) return;
  // 采样保持：尺寸对齐组维数（短补 0、长截断），非有限值清洗为 0（P1-6：
  // NaN/Inf 会穿透 std::clamp 污染模型反馈与 /plant cmd，与感知层 NaN→0 口径一致）。
  const size_t n = std::min(msg.data.size(), def_->count);
  bool bad = false;
  for (size_t i = 0; i < def_->count; ++i) {
    const double v = i < n ? msg.data[i] : 0.0;
    if (!std::isfinite(v)) {
      output_[i] = 0.0;
      bad = true;
    } else {
      output_[i] = v;
    }
  }
  if (bad) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                         "group %s output contains non-finite value, replaced with 0",
                         def_->name);
  }
  have_output_ = true;
  last_output_ts_ = std::chrono::steady_clock::now();
}

void GroupForwarder::on_perception(const ylr1d_perception::msg::JointStateEstimate & msg) {
  if (!def_) return;
  // 在感知层全量估计中定位本组（按 group_name 匹配），按关节名提取
  // position / velocity / acceleration（guard 已保证数值有限与等长，未命中保持原值）。
  // 位置组反馈 = position、速度组反馈 = velocity；velocity 另供算法层 PID D 项速度
  // 阻尼，acceleration 随 feedback 透传（算法层 estimate 工具按需取）。
  // 同时把测量交给模型预测器校正：(p,v) 独立互补校正（首帧 initialize、后续 correct，
  // 见 model_predictor.hpp）——位置、速度都被感知层测量缓慢牵引，模型速度贴真实被控对象。
  for (const auto & grp : msg.groups) {
    if (grp.group_name != def_->name) continue;
    // 提取本组测量（feedback_* 为 HMI 展示源）并构建 per-关节 has 标志
    std::vector<bool> has_pos(def_->count, false);
    std::vector<bool> has_vel(def_->count, false);
    for (size_t i = 0; i < def_->count; ++i) {
      double p = 0.0, v = 0.0, a = 0.0;
      const bool hp = sample_group(grp, def_->joints[i], grp.position, p);
      const bool hv = sample_group(grp, def_->joints[i], grp.velocity, v);
      const bool ha = sample_group(grp, def_->joints[i], grp.acceleration, a);
      if (hp) { feedback_pos_[i] = p; has_pos[i] = true; }
      if (hv) { feedback_vel_[i] = v; has_vel[i] = true; }
      if (ha) feedback_acc_[i] = a;
    }
    // 首帧初始化（对齐 plant_sim 口径），之后独立互补校正
    if (!predictor_.ready()) {
      predictor_.initialize(feedback_pos_, has_pos, feedback_vel_, has_vel);
      RCLCPP_INFO(node_->get_logger(), "group %s predictor initialized",
                  def_->name);
    } else {
      predictor_.correct(feedback_pos_, has_pos, feedback_vel_, has_vel);
    }
    have_feedback_ = true;
    return;
  }
}

bool GroupForwarder::output_fresh() const {
  if (!have_output_) return false;
  const auto age = std::chrono::steady_clock::now() - last_output_ts_;
  return age <= kStaleTimeout;
}

double GroupForwarder::output_age_seconds() const {
  if (!have_output_) return -1.0;
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_output_ts_).count();
}

void GroupForwarder::publish(double dt) {
  if (!def_) return;

  // 组期望（无条件发：算法层节点用首帧 input 初始化）→ /ctrl/<组>/input
  auto d = std_msgs::msg::Float64MultiArray();
  d.data = desired_;
  input_pub_->publish(d);

  // ── A-lite 模型推进：仅在模型就绪且算法层输出新鲜时积分 ──
  // 与物理层 plant_sim 积分逻辑一致（限速、位置组限位），dt = 控制周期。
  // 输出断流时模型冻结（物理层 cmd 同步急停，两者行为对齐）。
  if (predictor_.ready() && have_output_ && output_fresh()) {
    predictor_.predict(dt, output_);
    // 校正断流告警：模型长期无测量校正会偏离真实（Gazebo 位置伺服跟随命令，视觉正常，
    // 但控制环精度下降）。
    const auto age = std::chrono::steady_clock::now() - predictor_.last_correction_ts();
    if (age > std::chrono::seconds(2)) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "group %s perception feedback stale (model uncorrected %.1fs)",
                           def_->name, std::chrono::duration<double>(age).count());
    }
  }

  // 组反馈：A-lite 模型状态（模型就绪即回发）→ /ctrl/<组>/feedback。
  // 位置组反馈 position = 模型位置、velocity = 模型速度；速度组 position 恒 0、
  // velocity = 模型速度。acceleration 保留感知层值（算法层 PID 未消费）。
  if (predictor_.ready()) {
    const auto & mp = predictor_.position();
    const auto & mv = predictor_.velocity();
    auto f = ylr1d_perception::msg::JointGroupEstimate();
    f.group_name = def_->name;
    for (size_t i = 0; i < def_->count; ++i) {
      f.joint_names.push_back(def_->joints[i]);
      f.position.push_back(def_->is_position ? mp[i] : 0.0);
      f.velocity.push_back(mv[i]);
      f.acceleration.push_back(feedback_acc_[i]);
    }
    feedback_pub_->publish(f);
  }

  // 输出转发 /plant/<组>/cmd：
  //   - 未收到算法层输出 → 不发（等待算法层）
  //   - 输出断流（STALE）→ 不发 → 物理层仿真组件按 cmd 断流急停
  //     （位置组保持、速度组归零，见 ylr1d_plant plant_sim 组件）
  //   - 仿真组件无订阅 → 不发（避免空转刷话题），告警由节点聚合
  if (!have_output_ || !output_fresh()) return;
  if (!plant_cmd_has_subscribers()) return;
  auto cmd = std_msgs::msg::Float64MultiArray();
  cmd.data = output_;
  plant_cmd_pub_->publish(cmd);
}

void GroupForwarder::fill_state_msg(sensor_msgs::msg::JointState & msg) const {
  if (!def_) return;
  for (size_t i = 0; i < def_->count; ++i) {
    msg.name.push_back(def_->joints[i]);
    // 并行数组等长约定：position / velocity 均填充（速度组 position 恒 0）
    // 显示源 = 感知层估计（取代旧 Gazebo 过滤直取）。
    msg.position.push_back(def_->is_position ? feedback_pos_[i] : 0.0);
    msg.velocity.push_back(def_->is_position ? 0.0 : feedback_vel_[i]);
    msg.effort.push_back(0.0);
  }
}

}  // namespace ylr1d_control
