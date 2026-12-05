// 轮子组仿真节点实现 + main()（普通节点，独立可执行）。
#include "ylr1d_algorithm/wheel_node.hpp"
#include "ylr1d_algorithm/utils/pid_msg.hpp"

#include <cstddef>
#include <string>

namespace ylr1d_algorithm {

WheelSimNode::WheelSimNode(const rclcpp::NodeOptions & options)
    : SimNodeBase("wheels_sim", "wheels", 100.0, options) {
  // 装配组合控制器（默认参数 = 常量表）；plant 已迁移至物理层仿真组件，此处无被控对象。
  controller_.configure();
  bind(&controller_);

  // 参数/状态展示话题（alg → 展示，只读；调参走 /ctrl/wheels/command service）。
  param_pub_ = create_publisher<ylr1d_algorithm::msg::WheelParams>(
      "/ctrl/wheels/param", 10);
  state_pub_ = create_publisher<ylr1d_algorithm::msg::WheelState>(
      "/ctrl/wheels/state", 10);

  RCLCPP_INFO(get_logger(), "wheel sim node started (%zu joints, %.1f Hz)",
              group().count, 100.0);
}

void WheelSimNode::publish_params() {
  ylr1d_algorithm::msg::WheelParams m;
  m.name = "wheels";
  // 速度型无整体前馈，仅逐关节 PID 参数
  m.joints.resize(wheels::kJointCount);
  for (std::size_t j = 0; j < wheels::kJointCount; ++j) {
    fill_pid_param(m.joints[j], controller_,
                   wheels::kIdJointsPrefix + std::to_string(j));
  }
  // 关节名 + 限位（关节级，jointLimitFor 单一来源）
  fill_group_names_limits(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                          m.max_accel, group());
  param_pub_->publish(m);
}

void WheelSimNode::publish_state() {
  ylr1d_algorithm::msg::WheelState m;
  m.name = "wheels";
  // 逐关节状态（每单元 1 维）
  m.joints.resize(wheels::kJointCount);
  for (std::size_t j = 0; j < wheels::kJointCount; ++j) {
    fill_pid_state(m.joints[j], controller_,
                   wheels::kIdJointsPrefix + std::to_string(j));
  }
  for (std::size_t i = 0; i < group().count; ++i) {
    m.joint_names.push_back(group().joints[i]);
  }
  state_pub_->publish(m);
}

}  // namespace ylr1d_algorithm

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_algorithm::WheelSimNode>(
      rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
