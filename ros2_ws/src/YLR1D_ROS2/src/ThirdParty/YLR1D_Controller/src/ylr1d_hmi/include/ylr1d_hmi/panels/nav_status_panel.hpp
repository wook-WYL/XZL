#ifndef YLR1D_HMI__PANELS__NAV_STATUS_PANEL_HPP_
#define YLR1D_HMI__PANELS__NAV_STATUS_PANEL_HPP_

// rviz2 插件宿主（NavStatusPanel）：把 NavStatusWidget 包装成 rviz2 Panel，
// 随 nav.launch.py 的 nav_display.rviz 预加载（展示导航系统三类节点基本状况）。
// 用法同 MonitorRvizPanel：直接写进 rviz 配置 Panels 列表（GUI 手动保存自定义
// 面板会为空——须改 YAML，见 nav_display.rviz 的 Panels 段）。

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>

#include <QTimer>
#include <memory>

namespace ylr1d_hmi {

class NavStatusWidget;

/// rviz2 Panel plugin hosting the nav status widget.
class NavStatusPanel : public rviz_common::Panel {
  Q_OBJECT

public:
  explicit NavStatusPanel(QWidget * parent = nullptr);
  ~NavStatusPanel() override;

  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  std::shared_ptr<rclcpp::Node> node_;
  NavStatusWidget * widget_{nullptr};
  QTimer * spin_timer_{nullptr};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__NAV_STATUS_PANEL_HPP_