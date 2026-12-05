// 仿真被控对象实现（声明见 sim_plant.hpp）。
#include "ylr1d_plant/sim/sim_plant.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ylr1d_plant {

void SimPlant::configure(const std::vector<ylr1d_description::JointLimit> & limits,
                         bool is_position) {
  is_position_ = is_position;
  limits_ = limits;
  const Eigen::Index n = static_cast<Eigen::Index>(limits.size());
  position_.setZero(n);
  velocity_.setZero(n);
  initialized_ = false;
}

Eigen::VectorXd SimPlant::simulate(const Eigen::VectorXd & u, double dt) {
  // 核心推进：
  //   位置型（1/s²）：u → 速度限幅 → 速度积分 → 位置积分 → 位置限位 → 输出位置
  //   速度型（1/s）： u → 速度限幅 → 速度积分 → 输出速度
  // 防御：dt 非法时按 0 处理（本次不推进）；u 非有限值清洗为 0（NaN 会穿透 std::clamp）。
  if (!(dt > 0.0) || !std::isfinite(dt)) return state();
  Eigen::VectorXd uu = u;
  for (Eigen::Index i = 0; i < uu.size(); ++i) {
    if (!std::isfinite(uu[i])) uu[i] = 0.0;
  }
  const std::size_t n = limits_.size();
  velocity_ += uu * dt;
  for (std::size_t j = 0; j < n; ++j) {
    const double vmax = limits_[j].max_vel;
    velocity_[static_cast<Eigen::Index>(j)] =
        std::clamp(velocity_[static_cast<Eigen::Index>(j)], -vmax, vmax);
  }
  if (is_position_) {
    position_ += velocity_ * dt;
    for (std::size_t j = 0; j < n; ++j) {
      const auto & lim = limits_[j];
      if (lim.has_position_limit) {
        position_[static_cast<Eigen::Index>(j)] =
            std::clamp(position_[static_cast<Eigen::Index>(j)], lim.lower, lim.upper);
      }
    }
    return position_;
  }
  return velocity_;
}

const Eigen::VectorXd & SimPlant::state() const {
  return is_position_ ? position_ : velocity_;
}

void SimPlant::initialize(const Eigen::VectorXd & state) {
  // 初始化 = Gazebo 当前位置/速度（位置组 position、速度组 velocity）。
  if (is_position_) {
    position_ = state;
    velocity_.setZero(static_cast<Eigen::Index>(position_.size()));
  } else {
    velocity_ = state;
  }
  initialized_ = true;
}

std::size_t SimPlant::dim() const { return static_cast<std::size_t>(state().size()); }


}  // namespace ylr1d_plant
