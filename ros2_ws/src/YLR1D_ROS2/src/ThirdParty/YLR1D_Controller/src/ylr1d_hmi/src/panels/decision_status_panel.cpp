// rviz2 插件宿主实现（DecisionStatusPanel）：把 DecisionStatusWidget 包装成 rviz2 Panel 插件。
#include "ylr1d_hmi/panels/decision_status_panel.hpp"
#include "ylr1d_hmi/panels/decision_status_widget.hpp"

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

namespace ylr1d_hmi {

DecisionStatusPanel::DecisionStatusPanel(QWidget * parent)
  : rviz_common::Panel(parent)
{
  // 独立 context：/decision/status 与 /decision/health 不与任何 rviz display 重叠，
  // 但统一用独立 context 最稳妥（同 MoveitStatusPanel）。
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions opts;
  opts.context(context);
  opts.use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>("ylr1d_hmi_decision_status", opts);

  auto * lay = new QVBoxLayout(this);
  lay->setContentsMargins(2, 2, 2, 2);
  widget_ = new DecisionStatusWidget(node_, this);
  lay->addWidget(widget_);

  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, [this]() {
    if (rclcpp::ok()) rclcpp::spin_some(node_);
  });
  spin_timer_->start(20);
}

DecisionStatusPanel::~DecisionStatusPanel() {
  if (spin_timer_) spin_timer_->stop();
}

void DecisionStatusPanel::load(const rviz_common::Config &) {
  // No persistent panel state yet.
}

void DecisionStatusPanel::save(rviz_common::Config) const {
  // No persistent panel state yet.
}

}  // namespace ylr1d_hmi

PLUGINLIB_EXPORT_CLASS(ylr1d_hmi::DecisionStatusPanel, rviz_common::Panel)