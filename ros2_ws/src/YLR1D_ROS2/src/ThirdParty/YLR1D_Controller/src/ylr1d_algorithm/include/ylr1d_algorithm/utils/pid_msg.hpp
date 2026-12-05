#ifndef YLR1D_ALGORITHM__UTILS__PID_MSG_HPP_
#define YLR1D_ALGORITHM__UTILS__PID_MSG_HPP_

#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_algorithm/interface/controller.hpp"
#include "ylr1d_algorithm/msg/pid_param.hpp"
#include "ylr1d_algorithm/msg/pid_state.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <string>
#include <vector>

namespace ylr1d_algorithm {

/// 填充 PidParam：按 base_key（如 "whole"/"joints_3"/"gripper_1"）从控制器
/// 读 4 个标量参数（各 get_param 返回 1 维标量）。
inline void fill_pid_param(ylr1d_algorithm::msg::PidParam & p,
                           const Controller & c, const std::string & base_key) {
  p.kp = c.get_param(base_key + ".kp")(0);
  p.ki = c.get_param(base_key + ".ki")(0);
  p.kd = c.get_param(base_key + ".kd")(0);
  p.output_limit = c.get_param(base_key + ".output_limit")(0);
}

/// 填充 PidState：按 base_key 从控制器读 integral/prev_error
/// （维度 = 控制器当前输入通道：whole=组关节数、joints/gripper 逐单元=1）。
inline void fill_pid_state(ylr1d_algorithm::msg::PidState & s,
                           const Controller & c, const std::string & base_key) {
  const Eigen::VectorXd integral = c.get_state(base_key + ".integral");
  const Eigen::VectorXd prev = c.get_state(base_key + ".prev_error");
  s.integral.reserve(static_cast<std::size_t>(integral.size()));
  for (Eigen::Index i = 0; i < integral.size(); ++i) {
    s.integral.push_back(integral[i]);
  }
  s.prev_error.reserve(static_cast<std::size_t>(prev.size()));
  for (Eigen::Index i = 0; i < prev.size(); ++i) {
    s.prev_error.push_back(prev[i]);
  }
}

/// 填关节名 + 关节级限位数组（Params 消息通用，数组长度 = 组内关节数，顺序与
/// joint_names 对齐）。限位单一来源 = ylr1d_description/config/joint_config.hpp。
inline void fill_group_names_limits(std::vector<std::string> & names,
                                    std::vector<double> & lower,
                                    std::vector<double> & upper,
                                    std::vector<double> & max_vel,
                                    std::vector<double> & max_accel,
                                    const ylr1d_description::JointGroupDef & group) {
  names.reserve(group.count);
  lower.reserve(group.count);
  upper.reserve(group.count);
  max_vel.reserve(group.count);
  max_accel.reserve(group.count);
  for (std::size_t i = 0; i < group.count; ++i) {
    const ylr1d_description::JointLimit l =
        ylr1d_description::jointLimitFor(group.joints[i]);
    names.push_back(group.joints[i]);
    lower.push_back(l.lower);
    upper.push_back(l.upper);
    max_vel.push_back(l.max_vel);
    max_accel.push_back(l.max_accel);
  }
}

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__UTILS__PID_MSG_HPP_
