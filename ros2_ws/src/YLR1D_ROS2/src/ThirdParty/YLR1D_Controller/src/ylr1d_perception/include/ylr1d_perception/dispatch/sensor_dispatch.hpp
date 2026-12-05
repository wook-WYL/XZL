#ifndef YLR1D_PERCEPTION__DISPATCH__SENSOR_DISPATCH_HPP_
#define YLR1D_PERCEPTION__DISPATCH__SENSOR_DISPATCH_HPP_

#include "ylr1d_perception/dispatch/dispatch_node.hpp"

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>

namespace ylr1d_perception {

/// 分发层直通出口节点（对齐所有直通消费者：HMI / rsp / plant_sim / 转译层）。
///
/// 骨架 DispatchNodeBase：每个 SyncUnit 一个独立线程（每 topic 独立线程）。
///   27 路传感器：每路一个 SyncUnit<MsgT>（内部 /perception_self/sensors/<原话题>
///     → 对外 /perception/sensors/<原话题>，默认直通转发，含原 hmi_dispatch 的
///     SensorForwarder 职责）；
///   1 个关节 SyncUnit<JointState>（内部 /perception_self/sensors/joint_states →
///     全量 /perception/sensors/joint_states [原 joint_states_exit] + 按 5 组分话题
///     /perception/hmi/joints/<组> [原 hmi_dispatch JointForwarder]，纯原始内容、
///     不含 TD 估计、不钳制）。
/// 里程计（B4）：wheel_odometry 内部 /perception_self/odometry → 对外
/// /perception/odometry 直通转发（批次 4 约定对外 /perception/* 仅分发层发布）。
class SensorDispatch : public DispatchNodeBase
{
public:
  SensorDispatch()
    : DispatchNodeBase("sensor_dispatch")
  {
    for (const auto & spec : kSensorSpecs) {
      switch (spec.kind) {
        case SensorKind::Image:
          addUnit(makeForwardUnit<sensor_msgs::msg::Image>(spec));
          break;
        case SensorKind::CameraInfo:
          addUnit(makeForwardUnit<sensor_msgs::msg::CameraInfo>(spec));
          break;
        case SensorKind::PointCloud2:
          addUnit(makeForwardUnit<sensor_msgs::msg::PointCloud2>(spec));
          break;
        case SensorKind::LaserScan:
          addUnit(makeForwardUnit<sensor_msgs::msg::LaserScan>(spec));
          break;
        case SensorKind::Imu:
          addUnit(makeForwardUnit<sensor_msgs::msg::Imu>(spec));
          break;
      }
    }
    addUnit(makeJointUnit());
    // B4（I03）：里程计对外出口——wheel_odometry 内部输出经分发层转发
    // /perception/odometry（nav_msgs/Odometry 直通；对外 /perception/* 仅分发层发布）。
    {
      auto unit = std::make_unique<SyncUnit<nav_msgs::msg::Odometry>>(
          *this, kOdometrySelfTopic, rclcpp::QoS(10));
      unit->addOutput(kOdometryExternalTopic, rclcpp::QoS(10));
      addUnit(std::move(unit));
    }
    RCLCPP_INFO(get_logger(),
                "sensor_dispatch ready: %zu sensor streams -> /perception/sensors/*, "
                "joint states -> /perception/sensors/joint_states + /perception/hmi/joints/* (raw, no estimate), "
                "odometry -> /perception/odometry",
                kSensorSpecCount);
  }

private:
  /// 单路传感器直通单元：内部输入 → 对外同名输出（默认直通，零 handler）。
  template <typename MsgT>
  std::unique_ptr<SyncUnit<MsgT>> makeForwardUnit(const SensorTopicSpec & spec)
  {
    auto unit = std::make_unique<SyncUnit<MsgT>>(
        *this, internalSensorTopic(spec.topic), rclcpp::QoS(1));
    unit->addOutput(perceptionTopic(spec.topic), rclcpp::QoS(1));
    return unit;
  }

  /// 关节单元：全量（输出 0，原 joint_states_exit）+ 5 组分话题（输出 1..5，
  /// 原 hmi_dispatch JointForwarder）。轻核查：等长校验 + NaN→0 兜底（双保险）。
  std::unique_ptr<SyncUnitBase> makeJointUnit()
  {
    using JointState = sensor_msgs::msg::JointState;
    auto unit = std::make_unique<SyncUnit<JointState>>(
        *this, "/perception_self/sensors/joint_states", rclcpp::QoS(10));
    unit->addOutput("/perception/sensors/joint_states", rclcpp::QoS(10));  // 全量（出口）
    for (const auto & g : ylr1d_description::kJointGroups) {
      unit->addOutput(hmiJointTopic(g.name), rclcpp::QoS(10));             // 5 组分话题
    }
    unit->setHandler([](SyncUnit<JointState> & self) {
      const auto m = self.latest();
      if (!m) return;
      // 等长校验（receiver 已清洗，此处双保险，保证对外出口恒干净）。
      if (!(m->name.size() == m->position.size() &&
            m->name.size() == m->velocity.size() &&
            m->name.size() == m->effort.size())) {
        RCLCPP_WARN_THROTTLE(self.node().get_logger(), *self.node().get_clock(), 5000,
                             "malformed joint_states (%zu/%zu/%zu/%zu), skip frame",
                             m->name.size(), m->position.size(),
                             m->velocity.size(), m->effort.size());
        return;
      }
      // 输出 0：全量干净关节状态（NaN→0 兜底，转译层 / rsp / plant_sim 数据源）。
      auto full = JointState();
      full.header = m->header;
      full.name = m->name;
      full.position.resize(m->position.size());
      full.velocity.resize(m->velocity.size());
      full.effort.resize(m->effort.size());
      for (std::size_t i = 0; i < m->position.size(); ++i) {
        full.position[i] = finiteOrZero(m->position[i]);
        full.velocity[i] = finiteOrZero(m->velocity[i]);
        full.effort[i] = finiteOrZero(m->effort[i]);
      }
      self.publish(0, full);
      // 输出 1..5：按 5 组拆分（sensor_msgs/JointState 组内子集，纯原始、不钳制）。
      std::unordered_map<std::string, std::size_t> idx;
      idx.reserve(m->name.size());
      for (std::size_t i = 0; i < m->name.size(); ++i) idx[m->name[i]] = i;
      std::size_t o = 1;
      for (const auto & g : ylr1d_description::kJointGroups) {
        auto out = JointState();
        out.header = m->header;
        for (std::size_t j = 0; j < g.count; ++j) {
          const auto it = idx.find(g.joints[j]);
          if (it == idx.end()) continue;   // 组内关节缺失则跳过（防御，正常不会）
          const std::size_t i = it->second;
          out.name.push_back(m->name[i]);
          out.position.push_back(finiteOrZero(m->position[i]));
          out.velocity.push_back(finiteOrZero(m->velocity[i]));
          out.effort.push_back(finiteOrZero(m->effort[i]));
        }
        self.publish(o++, out);
      }
    });
    return unit;
  }
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__DISPATCH__SENSOR_DISPATCH_HPP_
