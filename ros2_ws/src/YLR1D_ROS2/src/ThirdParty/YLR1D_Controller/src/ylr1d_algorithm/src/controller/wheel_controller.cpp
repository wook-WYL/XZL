// 轮子组组合控制器实现（声明见 wheel_node.hpp）。
#include "ylr1d_algorithm/wheel_node.hpp"

#include <string>
#include <utility>

namespace ylr1d_algorithm {

// ── 核心计算置顶（D2） ──
Eigen::VectorXd WheelController::compute(const Eigen::VectorXd & desired,
                                         const Eigen::VectorXd & feedback,
                                         double dt) {
  check::size(desired, wheels::kJointCount, "WheelController::compute");
  const Eigen::VectorXd fb =
      check::feedback(desired, feedback, "WheelController::compute");
  // 速度型：无整体前馈，各 PID 单元直接算 error = desired - feedback 切片
  u_.resize(static_cast<Eigen::Index>(wheels::kJointCount));
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const Eigen::Index jj = static_cast<Eigen::Index>(j);
    u_[jj] = joints_[j].compute(desired.segment(jj, 1), fb.segment(jj, 1), dt)[0];
  }
  return u_;
}

// ── 装配 ──
void WheelController::configure() {
  joints_.resize(wheels::kJointCount);
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    joints_[j].configure(PidLaw::Params{wheels::kKp[j], wheels::kKi[j],
                                        wheels::kKd[j],
                                        wheels::kOutputLimit[j]});
  }
  build_targets();
  u_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(wheels::kJointCount));
}

// ── 组合控制器自身参数 ──
void WheelController::apply_self(const std::string & param,
                                 const Eigen::VectorXd & value) {
  // 裸 output_limit → 广播到全部 joints；
  // key::split 已剥离 `controller.` 前缀，此处比较裸 key。
  if (param == wheels::kParamOutputLimitKey) {
    distribute(route(wheels::kIdJoints), param, value);
    return;
  }
  CompositeController::apply_self(param, value);  // 未知 → 抛异常
}

// ── 路由表装配（init 时自动构建键值对） ──
void WheelController::build_targets() {
  Units joints;
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    Units one{&joints_[j]};
    add_target(wheels::kIdJointsPrefix + std::to_string(j), std::move(one));
    joints.push_back(&joints_[j]);
  }
  add_target(wheels::kIdJoints, std::move(joints));
}

}  // namespace ylr1d_algorithm
