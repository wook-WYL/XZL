#ifndef YLR1D_HMI__PANELS__MOVEIT_STATUS_PANEL_HPP_
#define YLR1D_HMI__PANELS__MOVEIT_STATUS_PANEL_HPP_

// rviz2 插件宿主（MoveitStatusPanel）：把 MoveitStatusWidget 包装成 rviz2 Panel，
// 随 moveit rviz 配置预加载（展示机械臂规划层节点基本状况）。
// 用法同 NavStatusPanel：直接写进 rviz 配置 Panels 列表（GUI 手动保存自定义
// 面板会为空——须改 YAML，见 nav_display.rviz 的 Panels 段做法）。

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>

#include <QTimer>
#include <memory>

namespace ylr1d_hmi {

class MoveitStatusWidget;

/// rviz2 Panel plugin hosting the moveit status widget.
class MoveitStatusPanel : public rviz_common::Panel {
  Q_OBJECT

public:
  explicit MoveitStatusPanel(QWidget * parent = nullptr);
  ~MoveitStatusPanel() override;

  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  std::shared_ptr<rclcpp::Node> node_;
  MoveitStatusWidget * widget_{nullptr};
  QTimer * spin_timer_{nullptr};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__MOVEIT_STATUS_PANEL_HPP_