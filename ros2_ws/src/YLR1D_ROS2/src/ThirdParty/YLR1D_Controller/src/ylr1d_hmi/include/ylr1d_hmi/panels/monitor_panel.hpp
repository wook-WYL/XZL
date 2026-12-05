#ifndef YLR1D_HMI__PANELS__MONITOR_PANEL_HPP_
#define YLR1D_HMI__PANELS__MONITOR_PANEL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <std_srvs/srv/empty.hpp>
#include <QLineEdit>

#include <QWidget>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QListWidget>
#include <QTabWidget>
#include <QComboBox>
#include <QPlainTextEdit>
#include <QTimer>
#include <QString>

#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ylr1d_hmi/monitor/layer_registry.hpp"
#include "ylr1d_hmi/monitor/node_inspector.hpp"
#include "ylr1d_hmi/common/health_parse.hpp"
#include "ylr1d_hmi/config/joint_defs.hpp"
#include "ylr1d_hmi/common/sim_control.hpp"
#include "ylr1d_hmi/common/topic_status.hpp"

namespace ylr1d_hmi {

/// One logical sensor row: subscribes a topic, tracks liveness.
struct SensorRow {
  QString label;
  QString topic;
  int kind{0};  // 0=Image, 1=PointCloud2, 2=LaserScan, 3=IMU
  TopicStatus st;
  QLabel * cell{nullptr};
  /// 订阅时刻（H1：用于"从未收到数据"的启动宽限判定，避免启动早期误报）。
  std::chrono::steady_clock::time_point subscribed_at{};
};

/// One health topic（控制 /health/{chassis_control,arm_control}、物理 /health/plant_sim、
/// 感知 /perception/health，X1/A 档）：最近状态串 + 存活度。语义见 common/health_parse.hpp。
struct HealthRow {
  QString name;          // chassis_control / arm_control / plant_sim / perception
  QString topic;         // /health/<name> 或 /perception/health
  std::string status;    // 最近载荷：OK / STALE:<组> / NO_CMD_SUB:<组> / AWAITING_ACCEL / E_STOP
  TopicStatus st;
  std::chrono::steady_clock::time_point subscribed_at{};
};

/// A captured /rosout entry.
struct LogEntry {
  int level{20};       // rosgraph_msgs Log level
  QString source;      // node name
  QString text;        // message text
  double elapsed{-1};  // seconds since capture at display time (refreshed)
};

/// Rolling summary of startup milestones + anomaly counters.
struct Highlights {
  bool robot_spawned{false};
  bool cm_loaded{false};
  bool hw_ok{false};      // "Successful initialization of hardware 'GazeboSystem'"
  int controllers_active{0};
  int camera_pub{0};      // "Publishing camera info" lines
  int warn_total{0};
  int error_total{0};
};

/// 一个选中节点的话题 rate 统计（TopicStatus 持久订阅，频率/间隔优先）。
/// st 用 shared_ptr：订阅回调 lambda 捕获 shared_ptr，地址永远有效
/// （若按值持有 st，lambda 捕获局部引用 + move 进 vector 会悬垂，rate/age 恒为 -）。
struct TopicStat {
  std::string topic;
  std::string type;
  bool is_pub{true};            // true=发布侧（显示 rate/subs），false=订阅侧
  std::shared_ptr<TopicStatus> st{std::make_shared<TopicStatus>()};
  rclcpp::GenericSubscription::SharedPtr sub;
};

/// 一层标签页的 UI 句柄（层注册表驱动，动态构建）。
/// 下拉两种模式：
///   index 0 = "All nodes"（该层核心节点一览：在线/缺失 + 层健康）
///   index >0 = 具体节点详情（QTabWidget 子页）：
///     Publishes / Subscribes —— 表格（Topic/Type/Rate/Age/对端）+ 下拉选具体话题 +
///       文本框打印该话题详情（频率/间隔优先）
///     Services —— 表格（Name/Type）+ 下拉 + 文本框 + Call 按钮（std_srvs/Empty 可调用）
///     Parameters —— 表格（Name/Value）+ 下拉 + 文本框 + 输入框 + Apply 按钮（SetParameters）
///     Actions —— 表格（Name/Type）+ 下拉 + 文本框
struct LayerPage {
  const LayerSpec * spec{nullptr};
  QComboBox * node_cb_{nullptr};         // 下拉："All nodes" + 各核心节点
  QLabel * layer_health_lbl_{nullptr};   // 该层健康话题状态
  QTableWidget * all_table_{nullptr};    // "All nodes" 一览表（核心节点在线/缺失）
  QTabWidget * detail_tabs_{nullptr};    // 节点详情子页
  // Publishes / Subscribes
  QTableWidget * pub_table_{nullptr};
  QComboBox * pub_sel_{nullptr};         // 具体话题下拉（Publishes）
  QPlainTextEdit * pub_detail_{nullptr};
  QTableWidget * sub_table_{nullptr};
  QComboBox * sub_sel_{nullptr};         // 具体话题下拉（Subscribes）
  QPlainTextEdit * sub_detail_{nullptr};
  // Services
  QTableWidget * svc_table_{nullptr};
  QComboBox * svc_sel_{nullptr};
  QPlainTextEdit * svc_detail_{nullptr};
  QPushButton * svc_call_btn_{nullptr};  // Call（仅 std_srvs/Empty）
  // Parameters
  QTableWidget * param_table_{nullptr};
  QComboBox * param_sel_{nullptr};
  QPlainTextEdit * param_detail_{nullptr};
  QLineEdit * param_value_edit_{nullptr};  // 新值输入
  QPushButton * param_apply_btn_{nullptr}; // Apply（SetParameters）
  // Actions
  QTableWidget * act_table_{nullptr};
  QComboBox * act_sel_{nullptr};
  QPlainTextEdit * act_detail_{nullptr};
  QPushButton * restart_btn_{nullptr};   // 层级重启（B3 respawn 容器）
  NodeView view;                         // 选中节点动态详情缓存
  std::vector<TopicStat> topic_stats_;   // 选中节点各话题 rate 统计订阅
  std::string selected;                  // 当前选中节点（graph 全名；空=All nodes）
  // 服务/参数操作 client
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr empty_cli_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_params_cli_;
};

/// Simulation monitoring panel — the shared core used by both the rviz2
/// plugin (MonitorRvizPanel) and the standalone ylr1d_hmi_monitor window.
///
/// 定位（用户 2026-08-15）：monitor 首要任务是**监视系统是否正常并发现问题、
/// 提供解决方法**（层健康 / 核心节点 / 控制器 / 异常 / 日志），其次为外部
/// 不方便操作的内容提供接口（仿真控制、层重启；参数只读展示、服务/action 罗列）。
/// 与"需要具体信息进行控制"的 HMI 不同，monitor 不做精细控制，聚焦状态监视。
///
/// Tabs:
///   Overview — 全局状态 + 各层情况表 + 控制器 + 健康（**无感知内容**）
///   Log      — /rosout stream + filter + milestones/anomaly aggregation
///   Plant/Control/Algorithm/Perception/Translate/HMI — 每层一页（动态构建，
///     下拉 = 所有节点一览 + 节点详情；详情 = 发布/订阅/服务/参数/action 打印）
///   Sensors  — liveness of every sensor topic（专门界面，不堆 Overview）
///   Joints   — dropdown per joint group
///
/// Threading: mirrors the other panels — ROS callbacks run on the GUI thread
/// (a QTimer calls rclcpp::spin_some), so cached data needs no locking.
class MonitorWidget : public QWidget {
  Q_OBJECT

public:
  explicit MonitorWidget(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private:
  // ── ROS ──
  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_cli_;

  // Cached data (GUI thread only)
  sensor_msgs::msg::JointState::SharedPtr js_;
  bool clock_seen_{false};
  bool clock_recent_{false};
  double sim_sec_{-1.0};
  std::vector<std::string> detected_nodes_;
  bool controllers_ok_{false};
  std::vector<std::string> ctrl_names_, ctrl_states_, ctrl_types_;

  std::deque<LogEntry> log_buf_;
  size_t log_total_{0};
  Highlights hl_;
  std::deque<LogEntry> notable_;  // milestones + anomalies (bounded)

  std::vector<SensorRow> sensors_;
  std::vector<HealthRow> health_rows_;
  std::unique_ptr<NodeInspector> inspector_;

  // ── Timers ──
  QTimer * ros_timer_{nullptr};
  QTimer * poll_timer_{nullptr};
  QTimer * refresh_timer_{nullptr};

  // ── UI (Overview) ──
  QPushButton * btn_pause_{nullptr};
  QPushButton * btn_continue_{nullptr};
  QPushButton * btn_reset_sim_{nullptr};
  QPushButton * btn_reset_world_{nullptr};
  QLabel * sim_status_lbl_{nullptr};
  QLabel * stat_line_lbl_{nullptr};
  QLabel * health_lbl_{nullptr};
  QTableWidget * ctrl_table_{nullptr};
  QTableWidget * layer_table_{nullptr};   // 各层情况表（层 | 核心节点 | 层健康）
  QListWidget * anomaly_list_{nullptr};

  // ── UI (Log) ──
  QComboBox * log_level_cb_{nullptr};
  QComboBox * log_source_cb_{nullptr};
  QLabel * log_count_lbl_{nullptr};
  QLabel * milestone_lbl_{nullptr};
  QPushButton * log_save_btn_{nullptr};
  QPlainTextEdit * log_view_{nullptr};

  // ── UI (Sensors) ──
  QTableWidget * sensor_table_{nullptr};
  QLabel * sensor_issue_lbl_{nullptr};  // 传感器 no-data/stale 汇总（H1）

  // ── UI (Joints) ──
  QComboBox * joint_group_cb_{nullptr};
  QTableWidget * joint_table_{nullptr};
  std::vector<JointGroup> joint_groups_;

  // ── UI (层页) ──
  std::vector<LayerPage> layer_pages_;    // 每层一页（kLayers 顺序）

  // ── Bookkeeping ──
  TopicStatus js_st_;                              // /joint_states liveness
  std::chrono::steady_clock::time_point clock_last_{};
  bool poll_inflight_{false};
  /// list_controllers 连续失败次数（H2：≥3 升级为醒目告警，恢复清零）。
  int poll_fail_count_{0};
  bool log_dirty_{true};
  int summary_counter_{0};

  // ── Sim state (hysteresis against clock jitter on a loaded machine) ──
  enum class SimState { Unknown, Running, Paused };
  SimState sim_state_{SimState::Unknown};
  int stall_count_{0};
  std::unique_ptr<SimControl> sim_ctl_;

  // ── Helpers ──
  template<typename MsgT>
  rclcpp::SubscriptionBase::SharedPtr makeStatusSub(const std::string & topic,
                                                    TopicStatus * st);

  void onRosSpin();
  void onPoll();
  void onRefresh();
  void onLogFilterChanged();
  void onJointGroupChanged(int index);
  void onLayerNodeChanged(int layer_idx);
  void onLayerRestart(int layer_idx);
  void onLayerSelChanged(int layer_idx, int which);   // which: 0=pub 1=sub 2=svc 3=param 4=act
  void onLayerSvcCall(int layer_idx);
  void onLayerParamApply(int layer_idx);

  void onSimPause();
  void onSimContinue();
  void onSimResetSim();
  void onSimResetWorld();
  void onSaveLog();

  void onRosout(const rcl_interfaces::msg::Log::SharedPtr m);
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr m);
  void onClock(const rosgraph_msgs::msg::Clock::SharedPtr m);
  void classifyLog(const LogEntry & e);

  void buildUi();
  QWidget * buildOverview();
  QWidget * buildLog();
  QWidget * buildSensors();
  QWidget * buildJoints();
  QWidget * buildLayerPage(int layer_idx);

  void refreshOverview();
  void refreshHealth();
  void refreshLog();
  void refreshSensors();
  void refreshJoints();
  void refreshLayerPage(int layer_idx);
  void renderNodeDetails(int layer_idx);
  void renderTopicDetail(QPlainTextEdit * view, const QString & topic,
                         bool is_pub, const LayerPage & page);
  void updateNotables();
  void addAnomaly(const QString & text, const QString & color);
  /// Log entries passing the current Level/Source filter — shared by
  /// refreshLog() and the Save-to-file action.
  std::vector<LogEntry> visibleLogEntries() const;

  /// HTML-color a log line for the plain-text stream.
  static QString logHtml(const LogEntry & e);
  static QString levelName(int level);
};

/// Liveness-only subscription: touches the row's TopicStatus on every message.
template<typename MsgT>
rclcpp::SubscriptionBase::SharedPtr MonitorWidget::makeStatusSub(
    const std::string & topic, TopicStatus * st) {
  return node_->create_subscription<MsgT>(
    topic, 1,
    [st](const MsgT &) { st->touch(); });
}

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__MONITOR_PANEL_HPP_