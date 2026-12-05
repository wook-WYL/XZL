// 躯干组仿真节点实现 + main()（普通节点，独立可执行）。
#include "ylr1d_algorithm/torso_node.hpp"
#include "ylr1d_algorithm/utils/pid_msg.hpp"

#include <cstddef>
#include <string>

namespace ylr1d_algorithm {

TorsoSimNode::TorsoSimNode(const rclcpp::NodeOptions & options)
    : SimNodeBase("torso_sim", "torso", 100.0, options) {
  // 装配组合控制器（默认参数 = 常量表）；plant 已迁移至物理层仿真组件，此处无被控对象。
  controller_.configure();
  bind(&controller_);

  // 参数/状态展示话题（alg → 展示，只读；调参走 /ctrl/torso/command service）。
  param_pub_ = create_publisher<ylr1d_algorithm::msg::TorsoParams>(
      "/ctrl/torso/param", 10);
  state_pub_ = create_publisher<ylr1d_algorithm::msg::TorsoState>(
      "/ctrl/torso/state", 10);

  RCLCPP_INFO(get_logger(), "torso sim node started (%zu joints, %.1f Hz)",
              group().count, 100.0);
}

void TorsoSimNode::publish_params() {
  ylr1d_algorithm::msg::TorsoParams m;
  m.name = "torso";
  // whole（P=1 整体前馈）+ 逐关节 PID 参数
  fill_pid_param(m.whole, controller_, "whole");
  m.joints.resize(torso::kJointCount);
  for (std::size_t j = 0; j < torso::kJointCount; ++j) {
    fill_pid_param(m.joints[j], controller_,
                   torso::kIdJointsPrefix + std::to_string(j));
  }
  // 关节名 + 限位（关节级，jointLimitFor 单一来源）
  fill_group_names_limits(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                          m.max_accel, group());
  param_pub_->publish(m);
}

void TorsoSimNode::publish_state() {
  ylr1d_algorithm::msg::TorsoState m;
  m.name = "torso";
  // whole 状态（维度 = 组关节数）+ 逐关节状态（每单元 1 维）
  fill_pid_state(m.whole, controller_, "whole");
  m.joints.resize(torso::kJointCount);
  for (std::size_t j = 0; j < torso::kJointCount; ++j) {
    fill_pid_state(m.joints[j], controller_,
                   torso::kIdJointsPrefix + std::to_string(j));
  }
  for (std::size_t i = 0; i < group().count; ++i) {
    m.joint_names.push_back(group().joints[i]);
  }
  state_pub_->publish(m);
}

}  // namespace ylr1d_algorithm

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_algorithm::TorsoSimNode>(
      rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
