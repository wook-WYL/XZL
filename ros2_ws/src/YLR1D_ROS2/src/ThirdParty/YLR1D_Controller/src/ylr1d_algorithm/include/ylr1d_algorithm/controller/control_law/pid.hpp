#ifndef YLR1D_ALGORITHM__CONTROLLER__CONTROL_LAW__PID_HPP_
#define YLR1D_ALGORITHM__CONTROLLER__CONTROL_LAW__PID_HPP_

#include <Eigen/Dense>

#include <cstddef>
#include <string>

namespace ylr1d_algorithm {

/// PID 控制律（方案 §2.3/§2.7.1：**参数标量化 + 通道自动适配**）。
///
/// 一个 PID 只有 kp/ki/kd/output_limit 几个**标量**参数，与输入通道数无关；
/// 状态 integral_/prev_error_ 按当前输入维度自动定维（首次 compute 自适应，共用标量参数）。
/// 与 `Controller` 方法集一致，由 `ControllerT<PidLaw>` 适配为单元控制器。
///
/// 数据语义：input=给定值、feedback=闭环/外部依赖（可空，非空须与 input 同尺寸，否则抛异常）、
/// 输出=控制量 u。P=1 即 kp=1、ki=kd=0（复用本律，不必另设比例律）。
class PidLaw {
public:
  struct Params {
    double kp{0.0}, ki{0.0}, kd{0.0};
    double output_limit{0.0};  // 输出限幅；<=0 不限幅
  };

  /// 类型化批量配置（标量参数，通道自动适配；可重复调用热更新）。
  void configure(const Params & params);

  // ── 统一方法集（与 Controller 接口一致） ──
  /// 清空积分与微分历史（保持当前维度）。
  void initialize();
  /// 以特定状态（误差初值）初始化：prev_error 置为 state、积分清零。
  void initialize(const Eigen::VectorXd & state);
  /// input(给定值) → output(控制量)；feedback 空向量视为 0，非空尺寸不符抛异常。
  Eigen::VectorXd compute(const Eigen::VectorXd & input,
                          const Eigen::VectorXd & feedback, double dt);

  /// 带反馈速度的 compute（D 项用反馈速度速度阻尼 `-kd·v`，替代误差裸差分）：
  /// feedback_velocity 空向量 → 回落误差差分（兼容原行为）；非空须与 input 同尺寸
  /// （P/I 项不变，仅 D 项替换）。prev_error_ 两种模式均更新（状态一致性）。
  Eigen::VectorXd compute(const Eigen::VectorXd & input,
                          const Eigen::VectorXd & feedback, double dt,
                          const Eigen::VectorXd & feedback_velocity);
  /// set_param("kp"/"ki"/"kd"/"output_limit", v)：v 必须 1 维标量（广播/切片在组合层做）。
  void set_param(const std::string & key, const Eigen::VectorXd & value);
  Eigen::VectorXd get_param(const std::string & key) const;
  void set_state(const std::string & key, const Eigen::VectorXd & value);
  Eigen::VectorXd get_state(const std::string & key) const;
  void reset_state();
  std::size_t dim() const { return static_cast<std::size_t>(integral_.size()); }

  const Params & params() const { return params_; }

private:
  Params params_;                       // 4 个标量，与通道数无关
  Eigen::VectorXd integral_;            // 维度 = 当前输入通道（自动适配）
  Eigen::VectorXd prev_error_;
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__CONTROLLER__CONTROL_LAW__PID_HPP_
