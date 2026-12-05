#include "ylr1d_hmi/panels/moveit_panel.hpp"

#include <QApplication>
#include <QMainWindow>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

/// 规划层机械臂 HMI（模拟决策层下发 MoveIt 规划指令）：组合目标（part + 位姿/瞄准点 +
/// 夹爪模式 + 仅夹爪）→ /plan/moveit/moveit_move action（2026-08-20 topic→action 改造，
/// 编排由 moveit_goal_server 完成），显示当前末端位姿（TF）、action 目标状态（ACCEPTED/
/// EXECUTING/SUCCEEDED/ABORTED/REJECTED/CANCELED）与指令下发记录，支持取消。grasp_goal
/// 一键宏与抓取分步已删除（2026-08-18）。支持 offscreen 无头测试。
int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (moveit)");

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_moveit");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_moveit started (Qt GUI)");

  QMainWindow win;
  win.setWindowTitle("YLR1D 规划 HMI（机械臂 MoveIt）");
  win.setCentralWidget(new ylr1d_hmi::MoveitPanel(node, &win));
  win.resize(560, 760);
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