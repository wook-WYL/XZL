#ifndef YLR1D_ALGORITHM__CONTROLLER__COMPOSITE_CONTROLLER_HPP_
#define YLR1D_ALGORITHM__CONTROLLER__COMPOSITE_CONTROLLER_HPP_

#include "ylr1d_algorithm/interface/controller.hpp"
#include "ylr1d_algorithm/utils/param_key.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ylr1d_algorithm {

/// 组合控制器公共基类（方案 §2.8.1）：把"按 id 查表分发"的公共机制收敛进来。
/// 派生类只写三件事——单元声明、装配（configure 里 add_target 注册路由）、compute 组合流程；
/// 参数/状态的四路由方法、reset/initialize 遍历、广播分发全在此实现。
/// 基类不关心组合方式，只做路由与分发机制。
class CompositeController : public Controller {
public:
  void set_param(const std::string & key, const Eigen::VectorXd & value) override;
  Eigen::VectorXd get_param(const std::string & key) const override;
  void set_state(const std::string & key, const Eigen::VectorXd & value) override;
  Eigen::VectorXd get_state(const std::string & key) const override;
  void reset_state() override;
  void initialize() override;
  void initialize(const Eigen::VectorXd & /*state*/) override { initialize(); }

protected:
  using Units = std::vector<Controller *>;

  /// 派生类装配时注册路由：id → 单元集合（如 "joints" → 臂关节单元、"whole" → 单单元）。
  /// 同一单元可出现在多个目标（如 joints_[j] 同时在 "joints_<j>" 与 "joints"），不重复入 all_。
  void add_target(const std::string & id, Units units) {
    for (auto * u : units) {
      if (std::find(all_.begin(), all_.end(), u) == all_.end()) all_.push_back(u);
    }
    targets_[id] = std::move(units);
  }

  /// 查路由表；未命中抛 `invalid_argument`（B4：非法 id 不再静默吞掉）。
  const Units & route(const std::string & id) const;

  /// 广播分发（B2）：目标 m 个单元，value 1 维=广播、m 维=按切片、其余长度抛异常。
  void distribute(const Units & units, const std::string & param,
                  const Eigen::VectorXd & value) const;

  /// 组合控制器自身参数（key 无单元前缀）。派生类可覆盖；默认抛"未知自身参数"。
  virtual void apply_self(const std::string & param, const Eigen::VectorXd & value);

private:
  std::unordered_map<std::string, Units> targets_;  // 路由表（id → 单元集合）
  Units all_;                                       // 全部唯一单元（遍历 reset/initialize 用）
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__CONTROLLER__COMPOSITE_CONTROLLER_HPP_
