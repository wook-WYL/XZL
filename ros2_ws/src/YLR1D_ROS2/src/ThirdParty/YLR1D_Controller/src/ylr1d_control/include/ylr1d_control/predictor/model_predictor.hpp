#ifndef YLR1D_CONTROL__PREDICTOR__MODEL_PREDICTOR_HPP_
#define YLR1D_CONTROL__PREDICTOR__MODEL_PREDICTOR_HPP_

#include "ylr1d_description/config/joint_config.hpp"

#include <chrono>
#include <vector>

namespace ylr1d_control {

/// 控制层 A-lite 模型预测器（纯算法类，零 ROS 依赖，类比物理层 SimPlant）。
///
/// 职责：以控制频率（100Hz）用算法层输出 u 积分一份"虚拟对象"（predict），
/// 输出干净反馈状态（position/velocity）供算法层闭环——消除高延迟反馈导致的发散
/// （实测 kp=50/kd=12 在旧 8Hz 反馈下发散撞限位）；感知层测量（100Hz）仅作
/// 互补校正（initialize/correct），不进入快环。
///
/// 独立纯算法类：输入输出全 std::vector<double>，不碰 ROS 消息类型；由 GroupForwarder 组合持有。
///
/// 积分口径完全对齐物理层 SimPlant（sim_plant.cpp simulate）：
///   位置组：v += u·dt（clamp ±max_vel）→ p += v·dt（clamp 位置限位）
///   速度组：只积 v（clamp ±max_vel），主状态 = v
///
/// 校正口径：(p,v) 独立互补校正（αp=0.2 / αv=0.1，编译期常量 kAlphaP/kAlphaV，见 model_predictor.cpp）——
///   位置组：p += αp·(meas_p − p)，v += αv·(meas_v − v)   // 位置、速度都被测量缓慢牵引
///   速度组：v = meas_v                                     // 状态即速度，直接替换
/// 速度不只靠命令积分：被测量速度缓慢牵引后贴真实被控对象速度，D 项 -kd·v
/// 阻尼源更准。
class ModelPredictor {
public:
  /// 绑定组定义并构建限位表 / 定维 / 归零。def 须为非空有效组定义。
  void setup(const ylr1d_description::JointGroupDef * def);

  /// 首帧测量到达：初始化模型状态（对齐 plant_sim 初始化口径）——
  ///   位置组：p = meas_p（has 时），v = 0
  ///   速度组：v = meas_v（has 时）
  /// has_* 为 false 的关节保持 0。调用后 ready() 为 true，predict 开始积分。
  void initialize(const std::vector<double> & meas_pos, const std::vector<bool> & has_pos,
                  const std::vector<double> & meas_vel, const std::vector<bool> & has_vel);

  /// 推进一步（dt = 控制周期）。u 须与组维数等长（短则按 0 处理，防御异常输出）。
  /// 模型未初始化（ready 前）不积分。
  void predict(double dt, const std::vector<double> & u);

  /// 测量校正（感知层 100Hz 到达时）：(p,v) 独立互补校正。未初始化时忽略。
  void correct(const std::vector<double> & meas_pos, const std::vector<bool> & has_pos,
               const std::vector<double> & meas_vel, const std::vector<bool> & has_vel);

  const std::vector<double> & position() const { return pos_; }
  const std::vector<double> & velocity() const { return vel_; }
  bool ready() const { return ready_; }
  std::chrono::steady_clock::time_point last_correction_ts() const {
    return last_correction_ts_;
  }

private:
  const ylr1d_description::JointGroupDef * def_{nullptr};
  std::vector<ylr1d_description::JointLimit> limits_;  // 限位表（joint_config 单一来源）
  std::vector<double> pos_;                            // 虚拟对象位置（位置组）
  std::vector<double> vel_;                            // 虚拟对象速度（位置组/速度组）
  bool ready_{false};                                  // 已初始化（首帧测量到达）
  std::chrono::steady_clock::time_point last_correction_ts_{};  // 最近校正时刻（断流告警）
};

}  // namespace ylr1d_control

#endif  // YLR1D_CONTROL__PREDICTOR__MODEL_PREDICTOR_HPP_
