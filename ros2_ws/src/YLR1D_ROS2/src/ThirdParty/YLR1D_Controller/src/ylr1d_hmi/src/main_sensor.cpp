#include "ylr1d_hmi/panels/sensor_panel.hpp"

#include <QApplication>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

/// Standalone sensor visualization window（直连 Gazebo 版）。
///
/// Runs its own rclcpp node and spins it on the GUI thread (a 20 ms QTimer
/// calls spin_some), so ROS callbacks and the SensorPanel's refresh timer
/// both live on the GUI thread — no locking needed.
int main(int argc, char ** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName("YLR1D HMI (sensor direct)");

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ylr1d_hmi_sensor_direct");

  RCLCPP_INFO(node->get_logger(), "ylr1d_hmi_sensor_direct started (Qt GUI)");

  ylr1d_hmi::SensorPanel panel(node, /*use_perception=*/false);
  panel.resize(1000, 760);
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
