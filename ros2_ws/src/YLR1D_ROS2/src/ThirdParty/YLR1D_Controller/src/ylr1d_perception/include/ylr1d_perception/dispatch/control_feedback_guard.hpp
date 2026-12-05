#ifndef YLR1D_PERCEPTION__DISPATCH__CONTROL_FEEDBACK_GUARD_HPP_
#define YLR1D_PERCEPTION__DISPATCH__CONTROL_FEEDBACK_GUARD_HPP_

#include "ylr1d_perception/dispatch/dispatch_node.hpp"
#include "ylr1d_perception/msg/joint_state_estimate.hpp"

#include <cstddef>
#include <memory>
#include <string>

namespace ylr1d_perception {

/// 分发层守卫节点：控制层反馈链路的对外出口（对齐控制层）。
///
/// 骨架 DispatchNodeBase：1 个 SyncUnit<JointStateEstimate>（订阅内部估计
/// /perception_self/joint_state [joint_state_estimator TD 输出]），D3 核查后发布
/// 对外 /perception/joint_state（控制层 GroupForwarder 反馈源，话题名不变）。
/// 核查项（迁移自原 joint_state_guard）：
///   - 维度：组数与组名顺序 == ylr1d_description kJointGroups，组内关节数一致；
///   - 数值：position/velocity/acceleration 的 NaN/Inf → 0；
///   - 范围：position 对照物理限位钳制（全组）；TD 组（torso/left_arm/right_arm）
///     velocity/acceleration 对照 max_vel/max_accel 钳制（steering/wheels 透传不钳，
///     保底盘高速）；超限 WARN 记录；
///   - 新鲜度：SyncUnit::setStaleTimeout(2.0)，断流 WARN 告警（回调驱动自然停发，
///     下游经 /perception/health 判 STALE）。
/// 未来按算法层控制器拆分多个 SyncUnit（各提取一组、各一线程）只需 addUnit，
/// 骨架零改动。
class ControlFeedbackGuard : public DispatchNodeBase
{
public:
  ControlFeedbackGuard()
    : DispatchNodeBase("control_feedback_guard")
  {
    auto unit = std::make_unique<SyncUnit<msg::JointStateEstimate>>(
        *this, kEstimateSelfTopic, rclcpp::QoS(10));
    unit->addOutput("/perception/joint_state", rclcpp::QoS(10));
    unit->setStaleTimeout(2.0);
    unit->setHandler([](SyncUnit<msg::JointStateEstimate> & self) {
      const auto m = self.latest();
      if (!m) return;

      // ── 维度核查：组数 / 组名顺序 / 组内关节数 ──
      if (m->groups.size() != ylr1d_description::kJointGroupCount) {
        RCLCPP_WARN_THROTTLE(self.node().get_logger(), *self.node().get_clock(), 5000,
                             "estimate group count %zu != %zu, drop frame",
                             m->groups.size(), ylr1d_description::kJointGroupCount);
        return;
      }
      for (std::size_t i = 0; i < m->groups.size(); ++i) {
        const auto & g = m->groups[i];
        const auto * gd = &ylr1d_description::kJointGroups[i];
        if (g.group_name != gd->name ||
            g.joint_names.size() != gd->count ||
            g.position.size() != gd->count ||
            g.velocity.size() != gd->count ||
            g.acceleration.size() != gd->count) {
          RCLCPP_WARN_THROTTLE(self.node().get_logger(), *self.node().get_clock(), 5000,
                               "estimate group %s dim mismatch, drop frame", gd->name);
          return;
        }
      }

      // ── 数值 + 范围核查，输出钳制后的干净副本 ──
      auto out = *m;
      std::size_t n_clamped = 0;
      for (auto & g : out.groups) {
        const auto * gd = ylr1d_description::jointGroupFor(g.group_name);
        const bool td = isTdGroup(g.group_name);
        for (std::size_t j = 0; j < gd->count; ++j) {
          const std::string & jname = gd->joints[j];
          double p = finiteOrZero(g.position[j]);
          double v = finiteOrZero(g.velocity[j]);
          double a = finiteOrZero(g.acceleration[j]);
          if (p != g.position[j] || v != g.velocity[j] || a != g.acceleration[j]) {
            ++n_clamped;  // 数值脏数据被替换
          }
          const double pc = jointPositionClamp(jname, p);
          double vc = v, ac = a;
          if (td) {
            vc = jointVelocityClamp(jname, v);
            ac = jointAccelClamp(jname, a);
          }
          if (pc != p || vc != v || ac != a) ++n_clamped;
          g.position[j] = pc;
          g.velocity[j] = vc;
          g.acceleration[j] = ac;
        }
      }
      if (n_clamped > 0) {
        RCLCPP_WARN_THROTTLE(self.node().get_logger(), *self.node().get_clock(), 5000,
                             "%zu values clamped/replaced in estimate (TD 超限或脏数据)", n_clamped);
      }
      self.publish(0, out);
    });
    addUnit(std::move(unit));
    RCLCPP_INFO(get_logger(), "control_feedback_guard ready: %s -> /perception/joint_state (D3 checked)",
                kEstimateSelfTopic);
  }
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__DISPATCH__CONTROL_FEEDBACK_GUARD_HPP_
