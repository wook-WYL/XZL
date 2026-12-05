// camera_info_receiver —— 感知层接收层节点（CameraInfo 类）。
//
// 收集 3 相机 × rgb/depth/ir 共 9 路 camera_info，经统一框架 SensorReceiverNode
// 转发到内部 /perception_self/sensors/*（对外 /perception/sensors/* 由分发层
// sensor_dispatch 发布），并发布健康片段 /perception_self/health/camera_info_receiver。
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_perception::SensorReceiverNode<sensor_msgs::msg::CameraInfo>>(
      "camera_info_receiver", ylr1d_perception::SensorKind::CameraInfo);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
