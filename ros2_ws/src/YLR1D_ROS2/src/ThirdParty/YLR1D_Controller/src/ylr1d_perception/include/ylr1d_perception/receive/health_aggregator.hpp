#ifndef YLR1D_PERCEPTION__RECEIVE__HEALTH_AGGREGATOR_HPP_
#define YLR1D_PERCEPTION__RECEIVE__HEALTH_AGGREGATOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <map>
#include <string>
#include <vector>

namespace ylr1d_perception {

/// 参与健康聚合的接收节点（joint_state_receiver 断流靠日志告警，不参与 27 路健康表）。
inline constexpr std::array<const char *, 5> kHealthReceiverNames = {
  "image_receiver",
  "camera_info_receiver",
  "point_cloud_receiver",
  "laser_scan_receiver",
  "imu_receiver",
};

/// 健康聚合节点：订阅各接收节点 `/perception_self/health/<节点名>` 片段，
/// 500ms 合并发布对外 `/perception/health`（OK / STALE:<标签>(秒),...，语义与
/// 原 sensor_proxy 一致）。未收到某节点片段视为该节点不可用，计入 STALE。
class HealthAggregator : public rclcpp::Node
{
public:
  explicit HealthAggregator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void publishHealth();

  std::map<std::string, std::string> fragments_;   // 节点名 → 最近健康片段（空 = 未收到）
  // 订阅必须持有 SharedPtr，否则 create_subscription 临时对象析构即销毁订阅（ROS2 陷阱）。
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__RECEIVE__HEALTH_AGGREGATOR_HPP_
