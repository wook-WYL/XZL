// 控制层 A-lite 模型预测器实现（声明见 model_predictor.hpp）。
#include "ylr1d_control/predictor/model_predictor.hpp"

#include <algorithm>

namespace ylr1d_control {

namespace {

/// 位置校正强度 αp（互补滤波牵引）：感知层测量（100Hz）以 0.2 的比例把模型位置
/// 拉向测量。αp=1.0（直接替换）会把测量阶梯灌进反馈 → 算法层误差随测量阶梯跳变 →
/// u 阶梯 → plant_sim 积分震荡（torso 阶跃 peak-peak 0.34）；αp≈0.2 平滑阶梯同时
/// 保留漂移修正。调参改此编译期常量后重编（保持简单）。
constexpr double kAlphaP = 0.2;

/// 速度校正强度 αv：模型速度不只靠命令积分（动态中会偏离真实被控对象速度），
/// 以 0.1 的比例被测量速度缓慢牵引，贴真实速度后 D 项 -kd·v 阻尼源更准。
/// 实测定稿；调参改此编译期常量后重编（保持简单）。
constexpr double kAlphaV = 0.1;

}  // namespace

void ModelPredictor::setup(const ylr1d_description::JointGroupDef * def) {
  def_ = def;
  limits_.clear();
  for (size_t i = 0; i < def_->count; ++i) {
    limits_.push_back(ylr1d_description::jointLimitFor(def_->joints[i]));
  }
  pos_.assign(def_->count, 0.0);
  vel_.assign(def_->count, 0.0);
  ready_ = false;
}

void ModelPredictor::initialize(const std::vector<double> & meas_pos,
                                const std::vector<bool> & has_pos,
                                const std::vector<double> & meas_vel,
                                const std::vector<bool> & has_vel) {
  const bool pos = def_->is_position;
  for (size_t i = 0; i < def_->count; ++i) {
    // 对齐 plant_sim 初始化口径：位置组位置取测量（速度归零）、速度组速度取测量。
    pos_[i] = (pos && i < has_pos.size() && has_pos[i]) ? meas_pos[i] : 0.0;
    vel_[i] = pos ? 0.0
                  : ((i < has_vel.size() && has_vel[i]) ? meas_vel[i] : 0.0);
  }
  ready_ = true;
  last_correction_ts_ = std::chrono::steady_clock::now();
}

void ModelPredictor::predict(double dt, const std::vector<double> & u) {
  if (!ready_ || !def_) return;  // 首帧测量到达前不积分（状态为 0，积分会错误）
  const bool pos = def_->is_position;
  for (size_t i = 0; i < def_->count; ++i) {
    const auto & lim = limits_[i];
    const double ui = i < u.size() ? u[i] : 0.0;  // 防御算法层短输出
    double v = vel_[i] + ui * dt;
    vel_[i] = std::clamp(v, -lim.max_vel, lim.max_vel);
    if (pos) {
      double p = pos_[i] + vel_[i] * dt;
      if (lim.has_position_limit) p = std::clamp(p, lim.lower, lim.upper);
      pos_[i] = p;
    }
  }
}

void ModelPredictor::correct(const std::vector<double> & meas_pos,
                             const std::vector<bool> & has_pos,
                             const std::vector<double> & meas_vel,
                             const std::vector<bool> & has_vel) {
  if (!ready_ || !def_) return;  // 未初始化时忽略（forwarder 只在校正前 initialize）
  const bool pos = def_->is_position;
  for (size_t i = 0; i < def_->count; ++i) {
    if (pos) {
      // 位置组：位置与速度独立互补校正——测量缓慢牵引能校位置、速度同样可校
      // （观测器思想：(p,v) 联合校正，速度不只靠命令积分）。
      if (i < has_pos.size() && has_pos[i]) {
        pos_[i] += kAlphaP * (meas_pos[i] - pos_[i]);
      }
      if (i < has_vel.size() && has_vel[i]) {
        vel_[i] += kAlphaV * (meas_vel[i] - vel_[i]);
      }
    } else {
      // 速度组：状态即速度，直接替换（保持现状）。
      if (i < has_vel.size() && has_vel[i]) vel_[i] = meas_vel[i];
    }
  }
  last_correction_ts_ = std::chrono::steady_clock::now();
}

}  // namespace ylr1d_control
