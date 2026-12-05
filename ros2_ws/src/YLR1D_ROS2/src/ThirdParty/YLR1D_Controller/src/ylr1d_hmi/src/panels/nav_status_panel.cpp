// rviz2 插件宿主实现（NavStatusPanel）：把 NavStatusWidget 包装成 rviz2 Panel 插件。
#include "ylr1d_hmi/panels/nav_status_panel.hpp"
#include "ylr1d_hmi/panels/nav_status_widget.hpp"

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

namespace ylr1d_hmi {

NavStatusPanel::NavStatusPanel(QWidget * parent)
  : rviz_common::Panel(parent)
{
  // rviz2 会装全局 __node remap（把新节点改名 rviz2，冲突 + 错误 logger 名）。
  // 禁用全局参数，让本面板节点保持自己的名字。
  // 关键（2026-08-16 实测）：NavStatusWidget 订阅 amcl_pose/odom/cmd_vel，与 rviz 的
  // AMCL Pose / Odometry 显示订阅**同一话题**——若共享全局 context，rcl 报
  // "create_subscription ... incompatible type"（typesupport 来源不同）→ 面板加载失败。
  // 必须用**独立 context** 隔离（MonitorRvizPanel 无此问题：其订阅话题与 rviz display 不重叠）。
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions opts;
  opts.context(context);
  opts.use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>("ylr1d_hmi_nav_status", opts);

  auto * lay = new QVBoxLayout(this);
  lay->setContentsMargins(2, 2, 2, 2);
  widget_ = new NavStatusWidget(node_, this);
  lay->addWidget(widget_);

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, [this]() {
    if (rclcpp::ok()) rclcpp::spin_some(node_);
  });
  spin_timer_->start(20);
}

NavStatusPanel::~NavStatusPanel() {
  if (spin_timer_) spin_timer_->stop();
}

void NavStatusPanel::load(const rviz_common::Config &) {
  // No persistent panel state yet.
}

void NavStatusPanel::save(rviz_common::Config) const {
  // No persistent panel state yet.
}

}  // namespace ylr1d_hmi

PLUGINLIB_EXPORT_CLASS(ylr1d_hmi::NavStatusPanel, rviz_common::Panel)