#include "ylr1d_hmi/panels/plan_panel.hpp"

#include <QApplication>
#include <QMainWindow>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

/// 规划层 HMI（模拟决策层下发导航指令）：输入目标坐标 → NavigateToPose，
/// 显示 goal 状态 / 机器人位姿 / nav2 cmd_vel。支持 offscreen 无头测试。
int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (plan)");

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_plan");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_plan started (Qt GUI)");

  QMainWindow win;
  win.setWindowTitle("YLR1D 规划 HMI（决策层下发导航）");
  win.setCentralWidget(new ylr1d_hmi::PlanPanel(node, &win));
  win.resize(480, 320);
  win.show();

  QTimer spin_timer;
  spin_timer.start(20);
  QObject::connect(&spin_timer, &QTimer::timeout, [&node]() {
    if (rclcpp::ok())
      rclcpp::spin_some(node);
    else
      QApplication::quit();
  });

  const int ret = app.exec();
  rclcpp::shutdown();
  return ret;
}