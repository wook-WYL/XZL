// 转向组组合控制器实现（声明见 steering_node.hpp）。
#include "ylr1d_algorithm/steering_node.hpp"

#include <string>
#include <utility>

namespace ylr1d_algorithm {

// ── 核心计算置顶（D2） ──
Eigen::VectorXd SteeringController::compute(const Eigen::VectorXd & desired,
                                            const Eigen::VectorXd & feedback,
                                            double dt) {
  check::size(desired, steering::kJointCount, "SteeringController::compute");
  const Eigen::VectorXd fb =
      check::feedback(desired, feedback, "SteeringController::compute");
  // 整体前馈：P=1 → mid = desired（可换其他律）
  const Eigen::VectorXd mid = whole_.compute(desired, Eigen::VectorXd(), dt);
  const Eigen::VectorXd error = mid - fb;
  // 逐关节反馈 PID：误差切片交给各 joints_ 单元
  u_.resize(static_cast<Eigen::Index>(steering::kJointCount));
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const Eigen::VectorXd e = error.segment(static_cast<Eigen::Index>(j), 1);
    u_[static_cast<Eigen::Index>(j)] =
        joints_[j].compute(e, Eigen::VectorXd(), dt)[0];
  }
  return u_;
}

// ── 带反馈速度的核心计算（D 项用反馈速度做速度阻尼 `-kd·v`，A-lite 模型速度） ──
Eigen::VectorXd SteeringController::compute_with_velocity(
    const Eigen::VectorXd & desired, const Eigen::VectorXd & feedback,
    const Eigen::VectorXd & velocity, double dt) {
  check::size(desired, steering::kJointCount, "SteeringController::compute_with_velocity");
  const Eigen::VectorXd fb =
      check::feedback(desired, feedback, "SteeringController::compute_with_velocity");
  check::size(velocity, steering::kJointCount, "SteeringController::compute_with_velocity");
  // 整体前馈：P=1 → mid = desired（可换其他律）
  const Eigen::VectorXd mid = whole_.compute(desired, Eigen::VectorXd(), dt);
  const Eigen::VectorXd error = mid - fb;
  // 逐关节反馈 PID（D 项带反馈速度）：误差与速度切片交给各 joints_ 单元
  u_.resize(static_cast<Eigen::Index>(steering::kJointCount));
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const Eigen::VectorXd e = error.segment(static_cast<Eigen::Index>(j), 1);
    const Eigen::VectorXd v = velocity.segment(static_cast<Eigen::Index>(j), 1);
    u_[static_cast<Eigen::Index>(j)] =
        joints_[j].compute_with_velocity(e, Eigen::VectorXd(), v, dt)[0];
  }
  return u_;
}

// ── 装配 ──
void SteeringController::configure() {
  joints_.resize(steering::kJointCount);
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    joints_[j].configure(PidLaw::Params{steering::kKp[j], steering::kKi[j],
                                        steering::kKd[j],
                                        steering::kOutputLimit[j]});
  }
  // 整体前馈：标量参数、通道自适应（P=1 直通）
  whole_.configure(PidLaw::Params{steering::kWholeKp, steering::kWholeKi,
                                  steering::kWholeKd, 0.0});
  build_targets();
  u_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(steering::kJointCount));
}

// ── 组合控制器自身参数 ──
void SteeringController::apply_self(const std::string & param,
                                    const Eigen::VectorXd & value) {
  // 裸 output_limit → 广播到全部 joints；
  // key::split 已剥离 `controller.` 前缀，此处比较裸 key。
  if (param == steering::kParamOutputLimitKey) {
    distribute(route(steering::kIdJoints), param, value);
    return;
  }
  CompositeController::apply_self(param, value);  // 未知 → 抛异常
}

// ── 路由表装配（init 时自动构建键值对） ──
void SteeringController::build_targets() {
  Units single{&whole_};
  add_target(steering::kIdWhole, std::move(single));
  Units joints;
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    Units one{&joints_[j]};
    add_target(steering::kIdJointsPrefix + std::to_string(j), std::move(one));
    joints.push_back(&joints_[j]);
  }
  add_target(steering::kIdJoints, std::move(joints));
}

}  // namespace ylr1d_algorithm
