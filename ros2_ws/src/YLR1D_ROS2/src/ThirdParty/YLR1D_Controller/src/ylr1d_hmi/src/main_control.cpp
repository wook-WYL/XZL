// 控制层 HMI 入口：HmiWindow + buildUiLite()（观测 /joint_states，发送 /desired_joint_states）。
#include "ylr1d_hmi/panels/hmi_window.hpp"

#include <QApplication>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv) {
  // Qt 应用
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (control)");

  // ROS2 初始化
  rclcpp::init(argc, argv);

  // 创建节点（面向控制层 ylr1d_control）
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_control");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_control started (Qt GUI)");

  // 主窗口（lite 布局）
  ylr1d_hmi::HmiWindow window(node);
  window.buildUiLite();
  window.show();

  int ret = app.exec();

  rclcpp::shutdown();
  return ret;
}
