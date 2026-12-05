// laser_scan_receiver —— 感知层接收层节点（LaserScan 类）。
//
// 收集雷达 /radar/scan + 4 超声 /lf_ultrasonic/range 等共 5 路 LaserScan，
// 经统一框架 SensorReceiverNode 转发到内部 /perception_self/sensors/*（对外
// /perception/sensors/* 由分发层 sensor_dispatch 发布），并发布健康片段
// /perception_self/health/laser_scan_receiver。
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_perception::SensorReceiverNode<sensor_msgs::msg::LaserScan>>(
      "laser_scan_receiver", ylr1d_perception::SensorKind::LaserScan);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
