#include "ylr1d_hmi/panels/algorithm_panel.hpp"

#include <QApplication>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

/// 算法层 HMI 独立窗口：单 rclcpp 节点 + AlgorithmPanel（5 个控制器各一个标签页）。
///
/// 订阅 /ctrl/<组>/{input,feedback,output,param,state}（5 组 × 5 = 25 话题），
/// 监视各接口是否正常并按需展示消息内容。运行自身 rclcpp 节点并在 GUI 线程
/// 轮询（20ms QTimer 调 spin_some），ROS 回调与面板刷新同线程、无需加锁。
/// 算法层（sim_controller 容器）未启动时各接口显示 NO DATA 空转。
int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (algorithm controllers)");

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_algorithm");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_algorithm started (Qt GUI)");

  ylr1d_hmi::AlgorithmPanel panel(node);
  panel.resize(1000, 700);
  panel.show();

  QTimer spin_timer;
  spin_timer.start(20);
  QObject::connect(&spin_timer, &QTimer::timeout, [&node]() {
    if (rclcpp::ok())
      rclcpp::spin_some(node);
    else
      QApplication::quit();  // SIGINT/SIGTERM 后 rcl 已 shutdown，干净退出 Qt
  });

  const int ret = app.exec();

  rclcpp::shutdown();
  return ret;
}
