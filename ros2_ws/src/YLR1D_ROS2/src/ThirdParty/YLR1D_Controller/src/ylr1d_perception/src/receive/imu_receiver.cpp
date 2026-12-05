// imu_receiver —— 感知层接收层节点（Imu 类）。
//
// 收集 /imu_data 1 路 IMU，经统一框架 SensorReceiverNode
// 转发到内部 /perception_self/sensors/imu_data（对外 /perception/sensors/imu_data
// 由分发层 sensor_dispatch 发布），并发布健康片段 /perception_self/health/imu_receiver。
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_perception::SensorReceiverNode<sensor_msgs::msg::Imu>>(
      "imu_receiver", ylr1d_perception::SensorKind::Imu);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
