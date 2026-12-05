#ifndef YLR1D_ALGORITHM__UTILS__DIMENSION_HPP_
#define YLR1D_ALGORITHM__UTILS__DIMENSION_HPP_

#include <Eigen/Dense>

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace ylr1d_algorithm::check {

/// 尺寸校验：向量维度必须等于 n，否则抛 `invalid_argument`（C：算法层统一抛异常）。
inline void size(const Eigen::VectorXd & v, std::size_t n, const char * who) {
  if (v.size() != static_cast<Eigen::Index>(n)) {
    throw std::invalid_argument(std::string(who) + ": got size " +
                                std::to_string(static_cast<std::size_t>(v.size())) +
                                ", expected " + std::to_string(n));
  }
}

/// 反馈校验：空反馈合法（视为零向量，无反馈/外部依赖场景）；非空必须与 input 同尺寸，
/// 否则抛异常（替换旧实现"尺寸不符静默取 0"）。
inline Eigen::VectorXd feedback(const Eigen::VectorXd & input,
                                const Eigen::VectorXd & fb, const char * who) {
  if (fb.size() == 0) return Eigen::VectorXd::Zero(input.size());
  if (fb.size() != input.size()) {
    throw std::invalid_argument(std::string(who) + ": feedback size " +
                                std::to_string(static_cast<std::size_t>(fb.size())) +
                                " != input size " +
                                std::to_string(static_cast<std::size_t>(input.size())));
  }
  return fb;
}

/// 有限值校验：任一元素非有限（NaN/Inf）抛 `invalid_argument`（B3 参数合法性）。
inline void finite(const Eigen::VectorXd & v, const char * who) {
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    if (!std::isfinite(v[i])) {
      throw std::invalid_argument(std::string(who) + ": non-finite value");
    }
  }
}

}  // namespace ylr1d_algorithm::check

#endif  // YLR1D_ALGORITHM__UTILS__DIMENSION_HPP_
