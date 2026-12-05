#ifndef YLR1D_ALGORITHM__UTILS__ESTIMATE_HPP_
#define YLR1D_ALGORITHM__UTILS__ESTIMATE_HPP_

#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_perception/msg/joint_group_estimate.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace ylr1d_algorithm {

/// 从感知层 JointGroupEstimate 按关节名取指定字段值（反馈/速度提取）；
/// 未命中或非有限值 → 0.0（防御缺关节/脏数据）。
inline double estimate_field_of(
    const ylr1d_perception::msg::JointGroupEstimate & msg,
    const std::string & name, bool position_field) {
  const std::vector<double> & vec = position_field ? msg.position : msg.velocity;
  for (std::size_t i = 0; i < msg.joint_names.size() && i < vec.size(); ++i) {
    if (msg.joint_names[i] == name) {
      const double v = vec[i];
      return std::isfinite(v) ? v : 0.0;
    }
  }
  return 0.0;
}

/// 按组定义从估计消息提取整组反馈向量（位置组取 position、速度组取 velocity）。
inline Eigen::VectorXd extract_estimate_group(
    const ylr1d_perception::msg::JointGroupEstimate & msg,
    const ylr1d_description::JointGroupDef & group, bool position_field) {
  Eigen::VectorXd out(static_cast<Eigen::Index>(group.count));
  for (std::size_t i = 0; i < group.count; ++i) {
    out[static_cast<Eigen::Index>(i)] =
        estimate_field_of(msg, group.joints[i], position_field);
  }
  return out;
}

/// 从估计消息提取组速度向量（D 项用，A-lite 模型速度）。
inline Eigen::VectorXd extract_estimate_velocity(
    const ylr1d_perception::msg::JointGroupEstimate & msg,
    const ylr1d_description::JointGroupDef & group) {
  Eigen::VectorXd out(static_cast<Eigen::Index>(group.count));
  for (std::size_t i = 0; i < group.count; ++i) {
    out[static_cast<Eigen::Index>(i)] =
        estimate_field_of(msg, group.joints[i], false);
  }
  return out;
}

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__UTILS__ESTIMATE_HPP_
