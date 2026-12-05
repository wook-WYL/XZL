#ifndef YLR1D_PERCEPTION__ESTIMATOR__TRACKING_DIFFERENTIATOR_HPP_
#define YLR1D_PERCEPTION__ESTIMATOR__TRACKING_DIFFERENTIATOR_HPP_

#include <cmath>

namespace ylr1d_perception {

/// 韩京清二阶非线性跟踪微分器（TD）。
///
/// 从带噪声的位置信号 v 提取平滑位置 x1 与微分（速度）估计 x2：
///   x1 += h*x2
///   x2 += h*fst(x1 - v, x2, r, h)
/// 其中 fst 是最速控制综合函数（fhan）。r 为跟踪速度因子（越大跟踪越快、
/// 噪声越敏感），h 为采样步长（每帧实际 dt）。
///
/// 速度用「TD1：位置 → 速度」；加速度用「TD2：以 TD1 的速度估计为输入」，
/// 两段级联平滑，避免对位置直接差分的噪声放大。
class TrackingDifferentiator {
public:
  explicit TrackingDifferentiator(double r = 50.0) : r_(r) {}

  /// 设跟踪速度因子 r。
  void configure(double r) { r_ = r; }

  /// 重置：x1 跟踪给定初值、x2 归零（首帧初始化，避免瞬态）。
  void reset(double v) {
    x1_ = v;
    x2_ = 0.0;
  }

  /// 输入位置 v，以 dt 步长推进一步，返回当前微分（速度）估计 x2。
  double update(double v, double dt) {
    if (dt <= 0.0 || r_ <= 0.0) return x2_;
    const double r = r_;
    const double h = dt;
    const double e = x1_ - v;               // 跟踪误差
    const double d = r * h;
    const double d0 = h * d;
    const double y = e + h * x2_;
    const double a0 = std::sqrt(d * d + 8.0 * r * std::abs(y));
    const double a = (std::abs(y) > d0) ? x2_ + (a0 - d) * 0.5 * std::copysign(1.0, y)
                                        : x2_ + y / h;
    const double f = (std::abs(a) > d) ? -r * std::copysign(1.0, a) : -r * a / d;
    x1_ += h * x2_;
    x2_ += h * f;
    return x2_;
  }

  /// 当前平滑位置 x1。
  double position() const { return x1_; }
  /// 当前微分估计 x2。
  double velocity() const { return x2_; }

private:
  double r_{50.0};
  double x1_{0.0};
  double x2_{0.0};
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__ESTIMATOR__TRACKING_DIFFERENTIATOR_HPP_
