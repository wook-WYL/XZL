// 左臂组组合控制器实现（声明见 left_arm_node.hpp）。
#include "ylr1d_algorithm/left_arm_node.hpp"

#include <string>
#include <utility>

namespace ylr1d_algorithm {

// ── 核心计算置顶（D2） ──
Eigen::VectorXd LeftArmController::compute(const Eigen::VectorXd & desired,
                                           const Eigen::VectorXd & feedback,
                                           double dt) {
  check::size(desired, left_arm::kJointCount, "LeftArmController::compute");
  const Eigen::VectorXd fb =
      check::feedback(desired, feedback, "LeftArmController::compute");
  // 整体前馈：P=1 → mid = desired（可换其他律）
  const Eigen::VectorXd mid = whole_.compute(desired, Eigen::VectorXd(), dt);
  const Eigen::VectorXd error = mid - fb;
  // 逐关节反馈 PID：误差切片交给各 joints_ 单元
  u_.resize(static_cast<Eigen::Index>(left_arm::kJointCount));
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const Eigen::VectorXd e = error.segment(static_cast<Eigen::Index>(j), 1);
    u_[static_cast<Eigen::Index>(j)] =
        joints_[j].compute(e, Eigen::VectorXd(), dt)[0];
  }
  return u_;
}

// ── 带反馈速度的核心计算（D 项用反馈速度做速度阻尼 `-kd·v`，A-lite 模型速度） ──
Eigen::VectorXd LeftArmController::compute_with_velocity(
    const Eigen::VectorXd & desired, const Eigen::VectorXd & feedback,
    const Eigen::VectorXd & velocity, double dt) {
  check::size(desired, left_arm::kJointCount, "LeftArmController::compute_with_velocity");
  const Eigen::VectorXd fb =
      check::feedback(desired, feedback, "LeftArmController::compute_with_velocity");
  check::size(velocity, left_arm::kJointCount, "LeftArmController::compute_with_velocity");
  // 整体前馈：P=1 → mid = desired（可换其他律）
  const Eigen::VectorXd mid = whole_.compute(desired, Eigen::VectorXd(), dt);
  const Eigen::VectorXd error = mid - fb;
  // 逐关节反馈 PID（D 项带反馈速度）：误差与速度切片交给各 joints_ 单元
  u_.resize(static_cast<Eigen::Index>(left_arm::kJointCount));
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const Eigen::VectorXd e = error.segment(static_cast<Eigen::Index>(j), 1);
    const Eigen::VectorXd v = velocity.segment(static_cast<Eigen::Index>(j), 1);
    u_[static_cast<Eigen::Index>(j)] =
        joints_[j].compute_with_velocity(e, Eigen::VectorXd(), v, dt)[0];
  }
  return u_;
}

// ── 装配 ──
void LeftArmController::configure() {
  joints_.resize(left_arm::kJointCount);
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    // 逐关节参数表：夹爪与臂关节不同，由常量表直接表达，无 if 特判
    joints_[j].configure(PidLaw::Params{left_arm::kKp[j], left_arm::kKi[j],
                                        left_arm::kKd[j],
                                        left_arm::kOutputLimit[j]});
  }
  // 整体前馈：标量参数、通道自适应（P=1 直通）
  whole_.configure(PidLaw::Params{left_arm::kWholeKp, left_arm::kWholeKi,
                                  left_arm::kWholeKd, 0.0});
  build_targets();
  u_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(left_arm::kJointCount));
}

// ── 组合控制器自身参数 ──
void LeftArmController::apply_self(const std::string & param,
                                   const Eigen::VectorXd & value) {
  // 裸 output_limit → 广播到臂关节（夹爪用 gripper_list.output_limit）；
  // key::split 已剥离 `controller.` 前缀，此处比较裸 key。
  if (param == left_arm::kParamOutputLimitKey) {
    distribute(route(left_arm::kIdJoints), param, value);
    return;
  }
  CompositeController::apply_self(param, value);  // 未知 → 抛异常
}

// ── 路由表装配（init 时自动构建键值对） ──
void LeftArmController::build_targets() {
  Units single{&whole_};
  add_target(left_arm::kIdWhole, std::move(single));
  Units arm, gripper;
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    Units one{&joints_[j]};
    add_target(left_arm::kIdJointsPrefix + std::to_string(j), std::move(one));
    (j < left_arm::kGripperStart ? arm : gripper).push_back(&joints_[j]);
  }
  add_target(left_arm::kIdJoints, std::move(arm));       // 臂关节（< kGripperStart）
  add_target(left_arm::kIdGripper, std::move(gripper));  // 夹爪（>= kGripperStart）
}

}  // namespace ylr1d_algorithm
