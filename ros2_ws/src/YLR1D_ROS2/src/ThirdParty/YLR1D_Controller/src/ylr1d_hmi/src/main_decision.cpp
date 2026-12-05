#include "ylr1d_hmi/panels/decision_panel.hpp"

#include <QApplication>
#include <QMainWindow>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

/// 决策层 HMI：任务下拉框 + 手填参数 -> /decision/mission；显示任务状态 / 健康 / 指令记录。
int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (decision)");

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_decision");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_decision started (Qt GUI)");

  QMainWindow win;
  win.setWindowTitle("YLR1D 决策 HMI（任务下发）");
  win.setCentralWidget(new ylr1d_hmi::DecisionPanel(node, &win));
  win.resize(520, 460);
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