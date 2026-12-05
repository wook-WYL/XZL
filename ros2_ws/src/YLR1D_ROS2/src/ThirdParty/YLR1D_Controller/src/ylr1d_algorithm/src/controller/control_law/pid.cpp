// PidLaw 实现（向量化 PID：标量参数 + 通道自动适配，声明见 pid.hpp）。
#include "ylr1d_algorithm/controller/control_law/pid.hpp"

#include "ylr1d_algorithm/utils/dimension.hpp"

#include <stdexcept>
#include <string>

namespace ylr1d_algorithm {

void PidLaw::configure(const Params & params) { params_ = params; }

void PidLaw::initialize() {
  integral_.setZero();
  prev_error_.setZero();
}

void PidLaw::initialize(const Eigen::VectorXd & state) {
  integral_.setZero(state.size());
  prev_error_ = state;
}

Eigen::VectorXd PidLaw::compute(const Eigen::VectorXd & input,
                                const Eigen::VectorXd & feedback, double dt) {
  return compute(input, feedback, dt, Eigen::VectorXd());
}

Eigen::VectorXd PidLaw::compute(const Eigen::VectorXd & input,
                                const Eigen::VectorXd & feedback, double dt,
                                const Eigen::VectorXd & feedback_velocity) {
  if (dt <= 0.0) {
    throw std::invalid_argument("PidLaw: dt must be > 0");
  }
  const Eigen::VectorXd fb = check::feedback(input, feedback, "PidLaw");
  const Eigen::VectorXd error = input - fb;
  // 通道自动适配：状态维度 = 当前输入维度（共用标量参数）
  if (integral_.size() != error.size()) {
    integral_ = Eigen::VectorXd::Zero(error.size());
    prev_error_ = Eigen::VectorXd::Zero(error.size());
  }
  integral_ += error * dt;

  // 标量 × 向量；D 项两种模式：反馈速度阻尼（-kd·v，A-lite 模型速度）或
  // 误差裸差分（兼容原行为，无 velocity 时）。
  Eigen::VectorXd u = params_.kp * error + params_.ki * integral_;
  if (feedback_velocity.size() > 0) {
    if (feedback_velocity.size() != error.size()) {
      throw std::invalid_argument("PidLaw: feedback_velocity size " +
                                  std::to_string(feedback_velocity.size()) +
                                  " != input size " + std::to_string(error.size()));
    }
    u -= params_.kd * feedback_velocity;
  } else {
    u += params_.kd * (error - prev_error_) / dt;
  }
  prev_error_ = error;  // 两种模式均记录误差（状态一致性，切换模式不跳变）

  if (params_.output_limit > 0.0) {
    u = u.cwiseMax(-params_.output_limit).cwiseMin(params_.output_limit);
  }
  return u;
}

void PidLaw::set_param(const std::string & key, const Eigen::VectorXd & value) {
  const auto set_scalar = [this, &key, &value](double & dst) {
    if (value.size() != 1) {
      throw std::invalid_argument("PidLaw: '" + key + "' expects scalar, got " +
                                  std::to_string(value.size()));
    }
    check::finite(value, ("PidLaw: " + key).c_str());
    dst = value[0];
  };
  if (key == "kp") {
    set_scalar(params_.kp);
  } else if (key == "ki") {
    set_scalar(params_.ki);
  } else if (key == "kd") {
    set_scalar(params_.kd);
  } else if (key == "output_limit") {
    set_scalar(params_.output_limit);
  } else {
    throw std::invalid_argument("PidLaw: unknown param '" + key + "'");
  }
}

Eigen::VectorXd PidLaw::get_param(const std::string & key) const {
  if (key == "kp") return Eigen::VectorXd::Constant(1, params_.kp);
  if (key == "ki") return Eigen::VectorXd::Constant(1, params_.ki);
  if (key == "kd") return Eigen::VectorXd::Constant(1, params_.kd);
  if (key == "output_limit") return Eigen::VectorXd::Constant(1, params_.output_limit);
  throw std::invalid_argument("PidLaw: unknown param '" + key + "'");
}

void PidLaw::set_state(const std::string & key, const Eigen::VectorXd & value) {
  check::finite(value, ("PidLaw state " + key).c_str());
  if (key == "integral") {
    integral_ = value;
  } else if (key == "prev_error") {
    prev_error_ = value;
  } else {
    throw std::invalid_argument("PidLaw: unknown state '" + key + "'");
  }
}

Eigen::VectorXd PidLaw::get_state(const std::string & key) const {
  if (key == "integral") return integral_;
  if (key == "prev_error") return prev_error_;
  throw std::invalid_argument("PidLaw: unknown state '" + key + "'");
}

void PidLaw::reset_state() {
  integral_.setZero();
  prev_error_.setZero();
}

}  // namespace ylr1d_algorithm
