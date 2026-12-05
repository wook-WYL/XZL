#ifndef YLR1D_ALGORITHM__INTERFACE__CONTROLLER_HPP_
#define YLR1D_ALGORITHM__INTERFACE__CONTROLLER_HPP_

#include <Eigen/Dense>

#include <cstddef>
#include <string>

namespace ylr1d_algorithm {

/// 统一控制器接口（组级批量，算法/装配点"怎么算"的解释在此）。
///
/// 所有控制器——单元（由控制算法直接提供、可任意创建）与组合（由节点类创建、对控制流程
/// 负责、手工接线）——都是本接口的实例化。值类型统一用 `Eigen::VectorXd`：标量即一维向量，
/// 不同数据可拼接为向量、由控制器内部算法自行读取。
///
/// 统一方法集约定：
///   compute(input, feedback, dt)    核心计算：input(给定值) → output(控制量)；
///                                   output 维度 = dim()，由各控制器自行决定，接口不假设
///                                   input/output 尺寸守恒；feedback(反馈/外部依赖) 用于
///                                   闭环、自适应，可空
///   set_param/get_param       参数直控：按 key 直接设定/查看；组合控制器收到
///                                   "子控制器.参数" 形式，拆分后路由到对应子单元（见组合类）
///   set_state/get_state/reset_state 状态变量读写与重置（积分器状态、误差累积等）；组合控制器
///                                   同样按 "子控制器.状态" 路由
///   initialize                      默认清空内部状态；可重载为以特定参数/特定状态初始化
///   dim()                           输出向量维度（当前各实现是逐关节尺寸守恒，但接口不强制）
class Controller {
public:
  virtual ~Controller() = default;

  /// 核心计算：input → output（维度 = dim()）。feedback 可空（无反馈/外部依赖时传空向量）。
  virtual Eigen::VectorXd compute(const Eigen::VectorXd & input,
                                  const Eigen::VectorXd & feedback,
                                  double dt) = 0;

  /// 带反馈速度的核心计算（D 项用反馈速度做速度阻尼 `-kd·v`，替代误差裸差分）。
  /// velocity 为反馈速度（控制层 A-lite 模型速度，可空=同尺寸空向量）。默认实现回落
  /// compute(input, feedback, dt)（无速度 → 兼容旧行为），支持者 override。
  virtual Eigen::VectorXd compute_with_velocity(const Eigen::VectorXd & input,
                                                const Eigen::VectorXd & feedback,
                                                const Eigen::VectorXd & velocity,
                                                double dt) {
    (void)velocity;  // 默认实现不用反馈速度（回落 compute）；支持者 override
    return compute(input, feedback, dt);
  }

  /// 参数直控/查看：按 key（如 "kp"、"output_limit"）直接设定。
  virtual void set_param(const std::string & key, const Eigen::VectorXd & value) = 0;
  virtual Eigen::VectorXd get_param(const std::string & key) const = 0;

  /// 状态变量读写与重置。
  virtual void set_state(const std::string & key, const Eigen::VectorXd & value) = 0;
  virtual Eigen::VectorXd get_state(const std::string & key) const = 0;
  virtual void reset_state() = 0;

  /// 初始化：默认清空内部状态。
  virtual void initialize() = 0;

  /// 以特定状态初始化（可重载覆盖；默认退化为 initialize()）。
  virtual void initialize(const Eigen::VectorXd & /*state*/) { initialize(); }

  /// 输出向量维度。
  virtual std::size_t dim() const = 0;
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__INTERFACE__CONTROLLER_HPP_
