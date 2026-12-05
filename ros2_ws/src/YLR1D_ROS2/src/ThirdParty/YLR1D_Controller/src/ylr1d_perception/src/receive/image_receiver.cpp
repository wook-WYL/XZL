// image_receiver —— 感知层接收层节点（Image 类）。
//
// 收集 3 相机 × rgb/depth/ir 共 9 路 image_raw，经统一框架 SensorReceiverNode
// （接收线程写槽位 → 预处理线程恒等转发）转发到内部 /perception_self/sensors/*，
// 对外 /perception/sensors/* 由分发层 sensor_dispatch 发布；并发布健康片段
// /perception_self/health/image_receiver。
#include "ylr1d_perception/receive/sensor_receiver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_perception::SensorReceiverNode<sensor_msgs::msg::Image>>(
      "image_receiver", ylr1d_perception::SensorKind::Image);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
