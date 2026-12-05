#ifndef YLR1D_HMI__PANELS__HMI_WINDOW_HPP_
#define YLR1D_HMI__PANELS__HMI_WINDOW_HPP_

// 控制层 HMI 主窗口（HmiWindow）：观测 /joint_states，发送 /desired_joint_states。

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <QMainWindow>
#include <QVBoxLayout>
#include <QTreeWidget>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QGroupBox>
#include <QScrollArea>
#include <QTableWidget>
#include <QTabWidget>
#include <QTimer>
#include <QComboBox>
#include <QToolBar>
#include <QToolButton>
#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ylr1d_hmi/config/joint_defs.hpp"

namespace ylr1d_hmi {

/// Describe a joint in the UI
struct JointInfo {
  std::string name;       // ROS joint name
  QString label;          // display short name
  bool is_velocity{false};   // true = wheel (velocity control)
  bool is_prismatic{false};  // true = translational joint (unit: m / m/s)
  double lower{-3.14};       // position limits in SI (rad / m)
  double upper{3.14};
  double position{0.0};
  double velocity{0.0};
  double desired{0.0};
  QSlider * slider{nullptr};
  QDoubleSpinBox * spin{nullptr};
};

/// Display unit for revolute joints
enum class AngleUnit { Rad, Deg };
/// Display unit for prismatic joints
enum class LengthUnit { Meter, Millimeter };

/// 控制层 HMI 主窗口：共享 ROS 订阅/发布 + 观测表/控制行构建。
/// 无子类——由 main_control.cpp 直接实例化并调用 buildUiLite() 构建界面。
class HmiWindow : public QMainWindow {
  Q_OBJECT

public:
  explicit HmiWindow(rclcpp::Node::SharedPtr node);
  ~HmiWindow() override;

  /// Build the lite layout (Observe tables top + Control rows bottom).
  void buildUiLite();

protected:
  // Publish desired joint states
  void publishDesired();

  rclcpp::Node::SharedPtr node_;
  std::vector<JointInfo> joints_;
  std::map<std::string, size_t> name_to_idx_;

private slots:
  void onRosSpin();          // timer: spin + update observer
  void onSliderChanged(int value);   // slider drag
  void onSpinChanged(double value);  // spin box change

private:
  // ROS2
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr desired_pub_;

  // One observer table per joint group (Chassis/Torso/Left/Right)
  std::array<QTableWidget *, 4> obs_tables_{nullptr, nullptr, nullptr, nullptr};
  // Low-frequency send timer (GUI 触发 + 固定频率发送)
  QTimer * send_timer_{nullptr};
  bool desired_dirty_{false};
  size_t send_count_{0};
  size_t js_count_{0};
  // /joint_states 新鲜度：首帧/末帧时刻 + 是否收到过（H3：状态栏展示 age/Hz）
  std::chrono::steady_clock::time_point js_first_ts_{};
  std::chrono::steady_clock::time_point js_last_ts_{};
  bool js_seen_{false};

  // Status bar labels
  QLabel * js_status_lbl_{nullptr};
  QLabel * pub_status_lbl_{nullptr};
  QLabel * mode_lbl_{nullptr};

  // Toolbar widgets
  QComboBox * angle_unit_cb_{nullptr};
  QComboBox * length_unit_cb_{nullptr};
  QComboBox * rate_cb_{nullptr};
  QToolButton * auto_btn_{nullptr};
  QLabel * auto_ind_lbl_{nullptr};
  QToolButton * send_now_btn_{nullptr};

  // Display units (internal storage stays SI: rad / m)
  AngleUnit angle_unit_{AngleUnit::Rad};
  LengthUnit length_unit_{LengthUnit::Meter};

  // UI build helpers
  void buildStatusBar();
  void buildToolBar();
  QWidget * buildCard(int group_idx, const QString & title,
                      const QString & title_color,
                      const std::vector<JointDef> & defs);
  void addControlRow(QVBoxLayout * parent, const JointDef & d, size_t idx);

  // Unit conversion helpers (internal SI <-> display)
  double angleFactor() const;    // 1 (rad) or 180/pi (deg)
  double lengthFactor() const;   // 1 (m) or 1000 (mm)
  double toDisplay(double si, bool is_prismatic) const;
  double toSI(double display, bool is_prismatic) const;
  QString unitStr(bool is_prismatic) const;
  void applySpinRange(JointInfo & j);
  void refreshDisplays();
  void updateModeLabel();

  // Toolbar slots
  void onAngleUnitChanged(int index);
  void onLengthUnitChanged(int index);
  void onRateChanged(int index);
  void onAutoToggled(bool on);
  void onSendNow();

  // Publish desired joint states (only if dirty, called by send_timer_)
  void onSendTimer();

  QTimer * ros_timer_{nullptr};
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__HMI_WINDOW_HPP_
