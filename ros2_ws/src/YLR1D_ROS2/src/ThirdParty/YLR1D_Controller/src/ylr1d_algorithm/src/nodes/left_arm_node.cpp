// 左臂组仿真节点实现 + main()（普通节点，独立可执行）。
#include "ylr1d_algorithm/left_arm_node.hpp"
#include "ylr1d_algorithm/utils/pid_msg.hpp"

#include <cstddef>
#include <string>

namespace ylr1d_algorithm {

LeftArmSimNode::LeftArmSimNode(const rclcpp::NodeOptions & options)
    : SimNodeBase("left_arm_sim", "left_arm", 100.0, options) {
  // 装配组合控制器（默认参数 = 常量表）；plant 已迁移至物理层仿真组件，此处无被控对象。
  controller_.configure();
  bind(&controller_);

  // 参数/状态展示话题（alg → 展示，只读；调参走 /ctrl/left_arm/command service）。
  param_pub_ = create_publisher<ylr1d_algorithm::msg::ArmParams>(
      "/ctrl/left_arm/param", 10);
  state_pub_ = create_publisher<ylr1d_algorithm::msg::ArmState>(
      "/ctrl/left_arm/state", 10);

  RCLCPP_INFO(get_logger(), "left_arm sim node started (%zu joints, %.1f Hz)",
              group().count, 100.0);
}

void LeftArmSimNode::publish_params() {
  ylr1d_algorithm::msg::ArmParams m;
  m.name = "left_arm";
  // whole（P=1 整体前馈）+ 逐臂关节 PID + 逐夹爪 PID
  fill_pid_param(m.whole, controller_, "whole");
  m.joints.resize(left_arm::kGripperStart);
  for (std::size_t j = 0; j < left_arm::kGripperStart; ++j) {
    fill_pid_param(m.joints[j], controller_,
                   left_arm::kIdJointsPrefix + std::to_string(j));
  }
  m.gripper.resize(left_arm::kJointCount - left_arm::kGripperStart);
  for (std::size_t j = 0; j < m.gripper.size(); ++j) {
    fill_pid_param(m.gripper[j], controller_,
                   left_arm::kIdJointsPrefix +
                       std::to_string(left_arm::kGripperStart + j));
  }
  // 关节名 + 限位（关节级，jointLimitFor 单一来源；全部 9 关节）
  fill_group_names_limits(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                          m.max_accel, group());
  param_pub_->publish(m);
}

void LeftArmSimNode::publish_state() {
  ylr1d_algorithm::msg::ArmState m;
  m.name = "left_arm";
  // whole 状态（维度 = 组关节数）+ 逐臂关节/夹爪状态（每单元 1 维）
  fill_pid_state(m.whole, controller_, "whole");
  m.joints.resize(left_arm::kGripperStart);
  for (std::size_t j = 0; j < left_arm::kGripperStart; ++j) {
    fill_pid_state(m.joints[j], controller_,
                   left_arm::kIdJointsPrefix + std::to_string(j));
  }
  m.gripper.resize(left_arm::kJointCount - left_arm::kGripperStart);
  for (std::size_t j = 0; j < m.gripper.size(); ++j) {
    fill_pid_state(m.gripper[j], controller_,
                   left_arm::kIdJointsPrefix +
                       std::to_string(left_arm::kGripperStart + j));
  }
  for (std::size_t i = 0; i < group().count; ++i) {
    m.joint_names.push_back(group().joints[i]);
  }
  state_pub_->publish(m);
}

}  // namespace ylr1d_algorithm

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_algorithm::LeftArmSimNode>(
      rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
