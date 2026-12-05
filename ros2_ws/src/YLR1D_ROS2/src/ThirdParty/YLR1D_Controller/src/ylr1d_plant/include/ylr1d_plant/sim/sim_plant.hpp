#ifndef YLR1D_PLANT__SIM__SIM_PLANT_HPP_
#define YLR1D_PLANT__SIM__SIM_PLANT_HPP_

#include "ylr1d_description/config/joint_config.hpp"

#include <Eigen/Dense>

#include <cstddef>
#include <vector>

namespace ylr1d_plant {

/// 仿真被控对象（纯算法类）。
///
/// 位置型（1/s²）或速度型（1/s）积分，整体 Eigen 推进：
///   输入 u（加速度语义）→ 逐关节速度限幅 → 速度积分 → (位置积分 → 位置限位) → 输出主状态。
/// 位置型主状态 = position（含 max_vel 限速与位置限位钳制）；速度型主状态 = velocity（含
/// max_vel 限幅）。一个类覆盖 5 组（steering/wheels/torso/left_arm/right_arm），
/// configure 时按组定义区分（is_position）。
///
/// 限幅来源 = ylr1d_description/config/joint_config.hpp（全局单一来源，jointLimitFor 查表）。
/// 初始化 = Gazebo 当前位置（首帧 /perception/sensors/joint_states，感知层清洗后数据）。
class SimPlant {
public:
  SimPlant() = default;

  /// @param limits      逐关节限位（jointLimitFor 查表）
  /// @param is_position 位置型（1/s²）还是速度型（1/s）
  void configure(const std::vector<ylr1d_description::JointLimit> & limits,
                 bool is_position);

  /// 推进一步：u(加速度) → 主状态。u 维度须 = dim()（调用方保证）。
  Eigen::VectorXd simulate(const Eigen::VectorXd & u, double dt);

  /// 主状态（位置组 position / 速度组 velocity）。
  const Eigen::VectorXd & state() const;

  /// 以指定状态初始化（位置组 position、速度组 velocity；另一状态置 0）。
  void initialize(const Eigen::VectorXd & state);

  /// 输出维度。
  std::size_t dim() const;

  /// 是否已初始化（首帧 /perception/sensors/joint_states 的 Gazebo 位置）。
  bool initialized() const { return initialized_; }

  /// 位置型？（急停语义：位置组保持位置 / 速度组归零）。
  bool is_position() const { return is_position_; }

  /// 清除内部状态（置 0，未初始化）。
  void reset();

private:
  bool is_position_{true};
  std::vector<ylr1d_description::JointLimit> limits_;
  Eigen::VectorXd position_;   // 位置组积分位置（速度组恒 0，不用）
  Eigen::VectorXd velocity_;   // 位置组速度 / 速度组速度
  bool initialized_{false};
};

}  // namespace ylr1d_plant

#endif  // YLR1D_PLANT__SIM__SIM_PLANT_HPP_
