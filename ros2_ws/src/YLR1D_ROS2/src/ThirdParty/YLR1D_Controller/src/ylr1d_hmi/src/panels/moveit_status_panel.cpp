// rviz2 插件宿主实现（MoveitStatusPanel）：把 MoveitStatusWidget 包装成 rviz2 Panel 插件。
#include "ylr1d_hmi/panels/moveit_status_panel.hpp"
#include "ylr1d_hmi/panels/moveit_status_widget.hpp"

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

namespace ylr1d_hmi {

MoveitStatusPanel::MoveitStatusPanel(QWidget * parent)
  : rviz_common::Panel(parent)
{
  // 照 NavStatusPanel 的现成做法：**独立 context** 创建面板节点，避免与 rviz
  // display 共享全局 context 时 create_subscription 报 "incompatible type"
  // （typesupport 来源不同：rviz display 静态 vs Panel 动态加载）。虽然本面板
  // 订阅的 /plan/moveit/* 话题目前与 moveit rviz 显示不重叠，统一用独立 context
  // 最稳妥，后续加订阅（如 /joint_states）也不会踩坑。
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions opts;
  opts.context(context);
  opts.use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>("ylr1d_hmi_moveit_status", opts);

  auto * lay = new QVBoxLayout(this);
  lay->setContentsMargins(2, 2, 2, 2);
  widget_ = new MoveitStatusWidget(node_, this);
  lay->addWidget(widget_);

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, [this]() {
    if (rclcpp::ok()) rclcpp::spin_some(node_);
  });
  spin_timer_->start(20);
}

MoveitStatusPanel::~MoveitStatusPanel() {
  if (spin_timer_) spin_timer_->stop();
}

void MoveitStatusPanel::load(const rviz_common::Config &) {
  // No persistent panel state yet.
}

void MoveitStatusPanel::save(rviz_common::Config) const {
  // No persistent panel state yet.
}

}  // namespace ylr1d_hmi

PLUGINLIB_EXPORT_CLASS(ylr1d_hmi::MoveitStatusPanel, rviz_common::Panel)