#ifndef YLR1D_HMI__PANELS__DECISION_STATUS_PANEL_HPP_
#define YLR1D_HMI__PANELS__DECISION_STATUS_PANEL_HPP_

// rviz2 插件宿主（DecisionStatusPanel）：把 DecisionStatusWidget 包装成 rviz2 Panel 插件。
// 照 MoveitStatusPanel 的现成做法：**独立 context** 创建面板节点（避免与 rviz display
// 共享全局 context 时 create_subscription 报 incompatible type，陷阱 24）。
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include <QTimer>
#include <memory>

namespace ylr1d_hmi {

class DecisionStatusWidget;

class DecisionStatusPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit DecisionStatusPanel(QWidget * parent = nullptr);
  ~DecisionStatusPanel() override;

  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  std::shared_ptr<rclcpp::Node> node_;
  DecisionStatusWidget * widget_{nullptr};
  QTimer * spin_timer_{nullptr};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__DECISION_STATUS_PANEL_HPP_