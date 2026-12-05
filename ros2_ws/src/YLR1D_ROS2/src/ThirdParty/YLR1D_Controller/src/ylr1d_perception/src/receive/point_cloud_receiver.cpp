// point_cloud_receiver —— 感知层接收层节点（PointCloud2 类）。
//
// 收集 3 相机 × depth/points 共 3 路点云，经统一框架 SensorReceiverNode
// 转发到内部 /perception_self/sensors/*（对外 /perception/sensors/* 由分发层
// sensor_dispatch 发布），并发布健康片段 /perception_self/health/point_cloud_receiver。
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_perception::SensorReceiverNode<sensor_msgs::msg::PointCloud2>>(
      "point_cloud_receiver", ylr1d_perception::SensorKind::PointCloud2);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
