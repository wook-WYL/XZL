// wheel_odometry —— C1 轮式里程计节点（感知层高级感知）。
//
// 订阅 /perception_self/sensors/joint_states（感知层 joint_state_receiver 清洗后的全量
// 关节状态，100Hz），取底座 steering（位置）与 wheels（速度）8 个关节，按超定最小二乘
//   X = (AᵀA)⁻¹Aᵀb
// 解车体 (Vx, Vy, ω)。A 为 4×3，每轮一行 [cosα, sinα, x·sinα − y·cosα]，其中
// α = 转向关节角（C1 设计模型，感知层设计.md §2.3），b = 轮线速度 =
// kChassisTranslateRatio × 轮角速度（= 轮半径 × 角速度）。四轮车体坐标 (x, y) 与
// 轮半径取 ylr1d_description chassis_kinematics.hpp 单一来源（顺序 [RF, LF, RB, LB]）。
//
// 输出 /perception_self/odometry（nav_msgs/Odometry，twist.linear.x/y = Vx/Vy、
// twist.angular.z = ω；pose 协方差 T7 决策暂不填，frame 基准为车体系 Link_Base（与 URDF/TF 一致）。
// 与 translate 三模式自洽：纯平移（四轮同向）→ V=车速、ω=0；纯旋转（ROTATE_STEERING）
// → ω 满足 ROTATE_RATIO 关系（负号随 ratio）。
//
// 说明：steering 与 wheels 同在一个 JointState 消息内（joint_state_receiver 输出），
// 天然时间对齐，故 C1 单路订阅即可，无需 message_filters 双流同步（D1 机制已就位，
// 留待真正多路汇聚的需求）。
#include "ylr1d_perception/config/sensor_topics.hpp"
#include "ylr1d_description/config/chassis_kinematics.hpp"
#include "ylr1d_description/config/joint_config.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace ylr1d_perception {

namespace {

/// 从 JointState 按关节名取 position / velocity。找到且值有限 → true 并写出；
/// 未命中 / NaN → false（调用方保持上帧值；缺名不得静默当 0——B2-R2）。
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

/// 高斯消元（列主元）解 3×3 线性方程组 AtA·x = Atb。
void solve3(const double AtA[3][3], const double Atb[3], double x[3]) {
  double m[3][4];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) m[i][j] = AtA[i][j];
    m[i][3] = Atb[i];
  }
  for (int col = 0; col < 3; ++col) {
    int pivot = col;
    for (int r = col + 1; r < 3; ++r) {
      if (std::abs(m[r][col]) > std::abs(m[pivot][col])) pivot = r;
    }
    for (int j = col; j < 4; ++j) std::swap(m[col][j], m[pivot][j]);
    const double pv = m[col][col];
    for (int j = col; j < 4; ++j) m[col][j] /= pv;
    for (int r = 0; r < 3; ++r) {
      if (r == col) continue;
      const double f = m[r][col];
      for (int j = col; j < 4; ++j) m[r][j] -= f * m[col][j];
    }
  }
  for (int i = 0; i < 3; ++i) x[i] = m[i][3];
}

}  // namespace

class WheelOdometry : public rclcpp::Node {
public:
  WheelOdometry() : Node("wheel_odometry") {
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/perception_self/sensors/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr m) { onJointStates(m); });
    pub_ = create_publisher<nav_msgs::msg::Odometry>(kOdometrySelfTopic, 10);
    RCLCPP_INFO(get_logger(), "wheel_odometry ready -> %s", kOdometrySelfTopic);
  }

private:
  void onJointStates(const sensor_msgs::msg::JointState::SharedPtr m) {
    std::array<double, 4> alpha{};   // 转向角（rolling 方向角，C1 模型）
    std::array<double, 4> wheel{};   // 轮角速度
    for (int i = 0; i < 4; ++i) {
      // 缺名/NaN：保持上帧值（B2-R2，不得静默当 0 混进最小二乘）
      if (sample(*m, ylr1d_description::kSteeringJoints[i], false, alpha[i])) last_alpha_[i] = alpha[i];
      else alpha[i] = last_alpha_[i];
      if (sample(*m, ylr1d_description::kWheelJoints[i], true, wheel[i])) last_wheel_[i] = wheel[i];
      else wheel[i] = last_wheel_[i];
    }

    // A 4×3 + b（轮线速度 = 轮半径 × 角速度）。
    double A[4][3], b[4];
    for (int i = 0; i < 4; ++i) {
      const double c = std::cos(alpha[i]);
      const double s = std::sin(alpha[i]);
      const double x = ylr1d_description::kChassisWheelPositions[i][0];
      const double y = ylr1d_description::kChassisWheelPositions[i][1];
      A[i][0] = c;
      A[i][1] = s;
      A[i][2] = x * s - y * c;
      b[i] = ylr1d_description::kChassisTranslateRatio * wheel[i];
    }

    double AtA[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    double Atb[3] = {0.0, 0.0, 0.0};
    for (int r = 0; r < 4; ++r) {
      for (int i = 0; i < 3; ++i) {
        Atb[i] += A[r][i] * b[r];
        for (int j = 0; j < 3; ++j) AtA[i][j] += A[r][i] * A[r][j];
      }
    }
    // AtA 可能奇异（如四轮 α 一致纯平移时，sinα 列无约束 → Vy 方向不可观测）。
    // 加小正则化 εI 得最小范数解：ε 相对 AtA 量级（~0.1~4）可忽略，对零对角项
    // 给出近零解（Vy≈0），避免除零 nan。ε=1e-6 引入的偏差远小于传感器噪声。
    constexpr double kRidge = 1e-6;
    for (int i = 0; i < 3; ++i) AtA[i][i] += kRidge;
    double X[3] = {0.0, 0.0, 0.0};
    solve3(AtA, Atb, X);

    auto odom = nav_msgs::msg::Odometry();
    odom.header.stamp = m->header.stamp;
    // frame 与 URDF/TF 一致：底盘根 link 是 Link_Base（base_footprint → Link_Base）。
    // EKF（robot_localization）要求 odom.frame_id 在 TF 树中存在，写死 base_link 会导致
    // tf 查不到（P1 前置修复，2026-08-15）。
    odom.header.frame_id = "Link_Base";
    odom.child_frame_id = "Link_Base";
    odom.twist.twist.linear.x = X[0];
    odom.twist.twist.linear.y = X[1];
    odom.twist.twist.angular.z = X[2];
    pub_->publish(odom);
  }

  // 缺名/NaN 时保持的上帧值（B2-R2）
  std::array<double, 4> last_alpha_{};
  std::array<double, 4> last_wheel_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
};

}  // namespace ylr1d_perception

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::WheelOdometry>());
  rclcpp::shutdown();
  return 0;
}
