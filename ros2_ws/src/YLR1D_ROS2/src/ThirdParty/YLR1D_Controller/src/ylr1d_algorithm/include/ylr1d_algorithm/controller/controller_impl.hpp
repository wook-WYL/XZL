#ifndef YLR1D_ALGORITHM__CONTROLLER__CONTROLLER_IMPL_HPP_
#define YLR1D_ALGORITHM__CONTROLLER__CONTROLLER_IMPL_HPP_

#include "ylr1d_algorithm/interface/controller.hpp"

#include <Eigen/Dense>

#include <cstddef>
#include <string>
#include <type_traits>

namespace ylr1d_algorithm {

namespace detail {
/// 检测 LawT 是否提供 3 参数 compute(input, feedback, dt)。
template <typename LawT, typename = void>
struct has_compute : std::false_type {};
template <typename LawT>
struct has_compute<
    LawT,
    std::void_t<decltype(std::declval<LawT &>().compute(
        std::declval<const Eigen::VectorXd &>(), std::declval<const Eigen::VectorXd &>(),
        std::declval<double>()))>> : std::true_type {};

/// 检测 LawT 是否提供 4 参数 compute(input, feedback, dt, velocity) 重载
/// （支持反馈速度阻尼的律；不支持时 ControllerT 回退基类默认 compute）。
template <typename LawT, typename = void>
struct has_velocity_compute : std::false_type {};
template <typename LawT>
struct has_velocity_compute<
    LawT,
    std::void_t<decltype(std::declval<LawT &>().compute(
        std::declval<const Eigen::VectorXd &>(), std::declval<const Eigen::VectorXd &>(),
        std::declval<double>(), std::declval<const Eigen::VectorXd &>()))>>
    : std::true_type {};
}  // namespace detail

/// 单元控制器：把任意满足统一算法约定的 `LawT` 适配为 `Controller`（换算法 = 换模板实参）。
///
/// LawT 必须提供与 `Controller` 一致的方法集（compute / set_param / get_param /
/// set_state / get_state / reset_state / initialize / initialize(state) / dim），
/// 并附带 `Params` 结构与 `configure(const Params&)`（Params → 类型化注入）。
template <typename LawT>
class ControllerT final : public Controller {
public:
  static_assert(detail::has_compute<LawT>::value,
                "LawT must provide VectorXd compute(input, feedback, dt)");

  ControllerT() = default;

  /// 类型化批量注入（yaml → LawT::Params）。
  void configure(const typename LawT::Params & params) { law_.configure(params); }

  LawT & law() { return law_; }
  const LawT & law() const { return law_; }

  Eigen::VectorXd compute(const Eigen::VectorXd & input,
                          const Eigen::VectorXd & feedback, double dt) override {
    return law_.compute(input, feedback, dt);
  }

  /// 带反馈速度的 compute：LawT 支持 4 参数重载时透传（D 项用反馈速度阻尼），
  /// 否则回落基类默认 compute（无速度 → 兼容旧行为）。
  Eigen::VectorXd compute_with_velocity(const Eigen::VectorXd & input,
                                        const Eigen::VectorXd & feedback,
                                        const Eigen::VectorXd & velocity,
                                        double dt) override {
    if constexpr (detail::has_velocity_compute<LawT>::value) {
      return law_.compute(input, feedback, dt, velocity);
    } else {
      return compute(input, feedback, dt);
    }
  }

  void set_param(const std::string & key, const Eigen::VectorXd & value) override {
    law_.set_param(key, value);
  }
  Eigen::VectorXd get_param(const std::string & key) const override {
    return law_.get_param(key);
  }

  void set_state(const std::string & key, const Eigen::VectorXd & value) override {
    law_.set_state(key, value);
  }
  Eigen::VectorXd get_state(const std::string & key) const override {
    return law_.get_state(key);
  }
  void reset_state() override { law_.reset_state(); }

  void initialize() override { law_.initialize(); }
  void initialize(const Eigen::VectorXd & state) override { law_.initialize(state); }

  std::size_t dim() const override { return law_.dim(); }

private:
  LawT law_;
};

}  // namespace ylr1d_algorithm

#endif  // YLR1D_ALGORITHM__CONTROLLER__CONTROLLER_IMPL_HPP_
