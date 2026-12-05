#ifndef YLR1D_PLAN_MOVEIT__TRAJECTORY_DISCRETIZER_HPP_
#define YLR1D_PLAN_MOVEIT__TRAJECTORY_DISCRETIZER_HPP_

// 轨迹离散模块（规划层 P3，2026-08-17）——MoveIt 连续轨迹 → 离散 waypoint 序列。
// 模块化：后续改离散策略（等距/关键点/按时间插值/平滑）只改/换本模块，moveit_bridge 不动。

#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace ylr1d_plan_moveit {

/// 离散接口：把 MoveIt 规划的 RobotTrajectory 转成 waypoint 序列
/// （每个 waypoint = 一个规划组全部关节的位置向量，顺序与 ArmMove.positions 一致）。
class TrajectoryDiscretizer {
public:
  virtual ~TrajectoryDiscretizer() = default;
  virtual std::vector<std::vector<double>> discretize(
      const moveit_msgs::msg::RobotTrajectory & traj) = 0;
};

/// 等距采样实现：按"相邻关节最大变化量"采样，超过 max_step 就取一个点（含首尾）。
/// 默认 0.15 rad——7 关节臂全程约几个 waypoint，够 P3 验证"规划→到位"，密集平滑后期换实现。
class StepDiscretizer : public TrajectoryDiscretizer {
public:
  explicit StepDiscretizer(double max_step = 0.15) : max_step_(max_step) {}

  std::vector<std::vector<double>> discretize(
      const moveit_msgs::msg::RobotTrajectory & traj) override {
    std::vector<std::vector<double>> out;
    const auto & pts = traj.joint_trajectory.points;
    if (pts.empty()) return out;

    out.push_back(pts.front().positions);   // 起点
    std::vector<double> last = pts.front().positions;
    for (const auto & p : pts) {
      double max_d = 0.0;
      const size_t n = std::min(p.positions.size(), last.size());
      for (size_t i = 0; i < n; ++i) {
        max_d = std::max(max_d, std::abs(p.positions[i] - last[i]));
      }
      if (max_d >= max_step_) {
        out.push_back(p.positions);
        last = p.positions;
      }
    }
    // 终点（与最后已选点不同才加）
    if (out.back() != pts.back().positions) {
      out.push_back(pts.back().positions);
    }
    return out;
  }

private:
  double max_step_;
};

}  // namespace ylr1d_plan_moveit

#endif  // YLR1D_PLAN_MOVEIT__TRAJECTORY_DISCRETIZER_HPP_