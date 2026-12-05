// 监视面板核心实现（MonitorWidget）：Overview/Log/层页/Sensors/Joints，
// rviz2 插件与独立窗口共用（monitor 重构方案，2026-08-15 第二版）。
// 结构 = 层注册表驱动（layer_registry.hpp）+ 动态图探查（node_inspector.hpp）：
//   - Overview：全局状态 + 各层情况表 + 控制器 + 健康（无感知内容）；
//   - 层页：下拉 = "All nodes"（核心节点一览）+ 具体节点详情
//     （QTabWidget：Publishes/Subscribes/Services/Parameters/Actions，
//      QPlainTextEdit 直接打印，频率/间隔优先，参考 hmi_algorithm 的 dump_ 全量重写）；
//   - Sensors / Joints：专门界面（不堆 Overview）。
// 定位（用户 2026-08-15）：监视系统是否正常 + 发现问题 + 提供解决方法，
// 其次为外部不方便操作的内容提供接口（仿真控制 / 层重启 / 参数只读 / 服务罗列）。
// UI 文案全英文（WSL Qt 无 CJK 字体 → 乱码，见 hmi README §6.5）。
#include "ylr1d_hmi/panels/monitor_panel.hpp"

#include <QFileDialog>
#include <QFile>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QFont>
#include <QTableWidgetItem>
#include <QAbstractItemView>
#include <QBrush>
#include <QColor>
#include <QSet>
#include <QStringList>
#include <QTextStream>
#include <QProcess>

#include <cmath>
#include <chrono>
#include <cstring>
#include <iterator>
#include <set>
#include <string>
#include <utility>

#include "ylr1d_hmi/config/sensor_topics.hpp"
#include "ylr1d_hmi/config/joint_defs.hpp"
#include "ylr1d_hmi/common/sim_control.hpp"

namespace ylr1d_hmi {

namespace {

QTableWidget * makeTable(const std::vector<QString> & headers) {
  auto t = new QTableWidget(0, static_cast<int>(headers.size()));
  QStringList hl;
  for (const auto & h : headers) hl << h;
  t->setHorizontalHeaderLabels(hl);
  t->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  t->horizontalHeader()->setStretchLastSection(true);
  t->verticalHeader()->setVisible(false);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setSelectionMode(QAbstractItemView::NoSelection);
  t->setFocusPolicy(Qt::NoFocus);
  return t;
}

/// 短名 → graph 全名（未找到返回空串）。
QString graphFullName(const std::vector<std::string> & nodes, const QString & short_name) {
  for (const auto & n : nodes) {
    if (QString::fromStdString(NodeInspector::shortName(n)) == short_name)
      return QString::fromStdString(n);
  }
  return QString();
}

/// 层健康行查找：按话题名在 health_rows_ 中找（未找到返回 nullptr）。
const HealthRow * findHealthRow(const std::vector<HealthRow> & rows, const QString & topic) {
  for (const auto & r : rows) {
    if (r.topic == topic) return &r;
  }
  return nullptr;
}

/// 单行健康文本（含状态色 + 存活度；纯文本 + 色，不拼 HTML span——QTableWidgetItem
/// 不渲染 HTML，直接用 QLabel + setCellWidget 渲染）。
QString healthText(const HealthRow & h) {
  const double age = h.st.ageSeconds();
  const bool seen = h.st.count > 0;
  QString state = seen ? QString::fromStdString(h.status) : QStringLiteral("no data");
  if (age >= 0.0) state += QStringLiteral(" (%1s)").arg(age, 0, 'f', 1);
  return state;
}

QColor healthColor(const HealthRow & h) {
  if (h.st.count == 0) return QColor(136, 136, 136);
  switch (parseHealthState(h.status)) {
    case HealthState::Ok:          return QColor(60, 180, 80);
    case HealthState::Stale:       return QColor(230, 80, 80);
    case HealthState::NoCmdSub:    return QColor(230, 190, 60);
    case HealthState::EStop:       return QColor(230, 80, 80);
    case HealthState::Unavailable: return QColor(230, 190, 60);
    case HealthState::Awaiting:    return QColor(136, 136, 136);
    case HealthState::Unknown:     return QColor(136, 136, 136);
  }
  return QColor(136, 136, 136);
}

}  // namespace

// ============================================================
// Construction
// ============================================================
MonitorWidget::MonitorWidget(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(node)
{
  sensors_.clear();
  const auto now0 = std::chrono::steady_clock::now();
  for (const auto & s : kSensorSpecs) {
    SensorRow r;
    r.label = QLatin1String(s.label);
    r.topic = QLatin1String(s.topic);
    r.kind = s.kind;
    r.subscribed_at = now0;
    sensors_.push_back(std::move(r));
  }
  // X1（A 档）：健康话题统一消费——控制层 /health/{chassis_control,arm_control}、
  // 物理层 /health/plant_sim、感知层 /perception/health；状态串语义见 health_parse.hpp。
  // 先全部填充再订阅，保证 lambda 捕获的元素地址稳定（此后不再增删）。
  health_rows_.clear();
  struct { const char * name; const char * topic; } kHealthTopics[] = {
    {"chassis_control", "/health/chassis_control"},
    {"arm_control",     "/health/arm_control"},
    {"plant_sim",       "/health/plant_sim"},
    {"perception",      "/perception/health"},
  };
  for (const auto & t : kHealthTopics) {
    HealthRow h;
    h.name = QLatin1String(t.name);
    h.topic = QLatin1String(t.topic);
    h.subscribed_at = now0;
    health_rows_.push_back(std::move(h));
  }
  joint_groups_ = makeJointGroups();

  sim_ctl_ = std::make_unique<SimControl>(node_);
  inspector_ = std::make_unique<NodeInspector>(node_);

  buildUi();

  // ── Subscriptions ──
  subs_.push_back(node_->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 200,
    [this](const rcl_interfaces::msg::Log::SharedPtr m) { onRosout(m); }));
  subs_.push_back(node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr m) { onJointState(m); }));
  // /clock is published BEST_EFFORT by gazebo; default RELIABLE would silently
  // receive nothing, so the sim would look "no /clock" even while running.
  subs_.push_back(node_->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::QoS(10).best_effort(),
    [this](const rosgraph_msgs::msg::Clock::SharedPtr m) { onClock(m); }));

  for (auto & s : sensors_) {
    switch (s.kind) {
      case 0:
        subs_.push_back(makeStatusSub<sensor_msgs::msg::Image>(s.topic.toStdString(), &s.st));
        break;
      case 1:
        subs_.push_back(makeStatusSub<sensor_msgs::msg::PointCloud2>(s.topic.toStdString(), &s.st));
        break;
      case 2:
        subs_.push_back(makeStatusSub<sensor_msgs::msg::LaserScan>(s.topic.toStdString(), &s.st));
        break;
      case 3:
        subs_.push_back(makeStatusSub<sensor_msgs::msg::Imu>(s.topic.toStdString(), &s.st));
        break;
      default:
        break;
    }
  }
  for (auto & h : health_rows_) {
    subs_.push_back(node_->create_subscription<std_msgs::msg::String>(
      h.topic.toStdString(), 10,
      [this, &h](const std_msgs::msg::String::SharedPtr m) {
        h.status = m->data;
        h.st.touch();
      }));
  }

  list_cli_ = node_->create_client<controller_manager_msgs::srv::ListControllers>(
    "/controller_manager/list_controllers");

  // ── Timers（GUI 线程驱动 rclcpp::spin_some，缓存无需锁）──
  ros_timer_ = new QTimer(this);
  ros_timer_->setInterval(20);
  connect(ros_timer_, &QTimer::timeout, this, &MonitorWidget::onRosSpin);
  ros_timer_->start();

  poll_timer_ = new QTimer(this);
  poll_timer_->setInterval(2000);   // 2s：graph / controllers
  connect(poll_timer_, &QTimer::timeout, this, &MonitorWidget::onPoll);
  poll_timer_->start();

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(500); // 0.5s：UI 刷新
  connect(refresh_timer_, &QTimer::timeout, this, &MonitorWidget::onRefresh);
  refresh_timer_->start();
}

// ============================================================
// ROS callbacks
// ============================================================
void MonitorWidget::onRosSpin() {
  if (rclcpp::ok()) {
    rclcpp::spin_some(node_);
    inspector_->pumpParams();
  }
}

void MonitorWidget::onRosout(const rcl_interfaces::msg::Log::SharedPtr m) {
  if (m->name == node_->get_name()) return;  // skip our own chatter
  LogEntry e;
  e.level = m->level;
  e.source = QString::fromStdString(m->name);
  e.text = QString::fromStdString(m->msg);
  log_buf_.push_back(std::move(e));
  if (log_buf_.size() > 800) log_buf_.pop_front();
  ++log_total_;
  classifyLog(log_buf_.back());
  log_dirty_ = true;
}

void MonitorWidget::classifyLog(const LogEntry & e) {
  if (e.level >= 40) ++hl_.error_total;
  else if (e.level >= 30) ++hl_.warn_total;

  const QString & t = e.text;
  if (t.contains(QLatin1String("Successfully spawned entity"))) hl_.robot_spawned = true;
  if (t.contains(QLatin1String("Loading controller_manager"))) hl_.cm_loaded = true;
  if (t.contains(QLatin1String("Successful initialization of hardware"))) hl_.hw_ok = true;
  if (t.contains(QLatin1String("activate successful"))) ++hl_.controllers_active;
  if (t.contains(QLatin1String("Publishing camera info"))) ++hl_.camera_pub;

  bool anomaly = e.level >= 30;
  if (!anomaly) {
    static const char * kBadKeywords[] = {
      "not valid", "failed", "slower than", "TF_NAN", "NaN", "timed out", "error"};
    for (const char * kw : kBadKeywords) {
      if (t.contains(QLatin1String(kw))) { anomaly = true; break; }
    }
  }
  if (anomaly) {
    // Dedup consecutive identical entries.
    if (notable_.empty() || !(notable_.back().source == e.source && notable_.back().text == e.text)) {
      notable_.push_back(e);
      if (notable_.size() > 80) notable_.pop_front();
    }
  }
}

void MonitorWidget::onJointState(const sensor_msgs::msg::JointState::SharedPtr m) {
  js_ = m;
  js_st_.touch();
}

void MonitorWidget::onClock(const rosgraph_msgs::msg::Clock::SharedPtr m) {
  sim_sec_ = rclcpp::Time(m->clock).seconds();
  clock_seen_ = true;
  clock_last_ = std::chrono::steady_clock::now();
  // Any clock message immediately (re)asserts the running state — a single
  // fresh tick resets the stall counter, so transient jitter never flips the
  // indicator to PAUSED. Real pauses stop /clock and stay PAUSED.
  sim_state_ = SimState::Running;
  stall_count_ = 0;
}

void MonitorWidget::onPoll() {
  detected_nodes_ = inspector_->refreshGraph();

  if (!poll_inflight_ && list_cli_ && list_cli_->service_is_ready()) {
    auto req = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
    poll_inflight_ = true;
    auto cb = [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture fut) {
      poll_inflight_ = false;
      try {
        auto resp = fut.get();
        poll_fail_count_ = 0;  // H2：轮询恢复，清零连续失败计数
        controllers_ok_ = true;
        ctrl_names_.clear();
        ctrl_states_.clear();
        ctrl_types_.clear();
        for (const auto & c : resp->controller) {
          ctrl_names_.push_back(c.name);
          ctrl_states_.push_back(c.state);
          ctrl_types_.push_back(c.type);
        }
      } catch (const std::exception & e) {
        ++poll_fail_count_;  // H2：连续失败计数（≥3 在 updateNotables 升级为醒目告警）
        controllers_ok_ = false;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "list_controllers failed (%d consecutive): %s",
                             poll_fail_count_, e.what());
      }
    };
    list_cli_->async_send_request(req, cb);
  }
}

// ============================================================
// UI construction
// ============================================================
void MonitorWidget::buildUi() {
  auto tabs = new QTabWidget();
  tabs->setDocumentMode(true);
  tabs->addTab(buildOverview(), QStringLiteral("Overview"));
  tabs->addTab(buildLog(), QStringLiteral("Log"));
  // 层标签页（动态构建，层注册表驱动）
  layer_pages_.clear();
  for (int i = 0; i < static_cast<int>(kLayerCount); ++i) {
    tabs->addTab(buildLayerPage(i), QLatin1String(kLayers[i].title));
  }
  tabs->addTab(buildSensors(), QStringLiteral("Sensors"));
  tabs->addTab(buildJoints(), QStringLiteral("Joints"));

  auto lay = new QVBoxLayout(this);
  lay->setContentsMargins(4, 4, 4, 4);
  lay->addWidget(tabs);
}

QWidget * MonitorWidget::buildOverview() {
  auto wrap = new QWidget();
  auto v = new QVBoxLayout(wrap);
  v->setSpacing(6);

  // ── Sim control buttons (enabled once the gazebo services are up) ──
  auto btn_row = new QHBoxLayout();
  btn_pause_ = new QPushButton(QStringLiteral("Pause"));
  btn_continue_ = new QPushButton(QStringLiteral("Continue"));
  btn_reset_sim_ = new QPushButton(QStringLiteral("Reset Sim"));
  btn_reset_world_ = new QPushButton(QStringLiteral("Reset World"));
  for (auto * b : {btn_pause_, btn_continue_, btn_reset_sim_, btn_reset_world_}) {
    b->setEnabled(false);
    btn_row->addWidget(b);
  }
  btn_row->addStretch();
  v->addLayout(btn_row);
  connect(btn_pause_, &QPushButton::clicked, this, &MonitorWidget::onSimPause);
  connect(btn_continue_, &QPushButton::clicked, this, &MonitorWidget::onSimContinue);
  connect(btn_reset_sim_, &QPushButton::clicked, this, &MonitorWidget::onSimResetSim);
  connect(btn_reset_world_, &QPushButton::clicked, this, &MonitorWidget::onSimResetWorld);

  // ── Sim status bar — colored background reflects the state ──
  sim_status_lbl_ = new QLabel(QStringLiteral("\u25CF --"));
  sim_status_lbl_->setStyleSheet(
    QStringLiteral("color:#fff; background:#555; padding:4px 10px; border-radius:3px;"));
  v->addWidget(sim_status_lbl_);

  // ── One quiet stats line (no box) ──
  stat_line_lbl_ = new QLabel(QStringLiteral("js -- | nodes -- | controllers --"));
  stat_line_lbl_->setStyleSheet(QStringLiteral("color:#bbb;"));
  v->addWidget(stat_line_lbl_);

  // ── 控制层 + 物理层健康（X1）；感知层健康在 Perception 页展示（Overview 无感知内容）──
  health_lbl_ = new QLabel(QStringLiteral("Health: --"));
  health_lbl_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  health_lbl_->setStyleSheet(QStringLiteral("color:#bbb;"));
  v->addWidget(health_lbl_);

  auto ctrl_box = new QGroupBox(QStringLiteral("Controllers"));
  auto cv = new QVBoxLayout(ctrl_box);
  ctrl_table_ = makeTable({"Name", "State", "Type"});
  cv->addWidget(ctrl_table_);
  v->addWidget(ctrl_box);

  // ── 各层情况表（层 | 核心节点在线/期望 | 层健康）——监控"整层是否正常"的入口 ──
  auto layer_box = new QGroupBox(QStringLiteral("Layers"));
  auto lv = new QVBoxLayout(layer_box);
  layer_table_ = makeTable({"Layer", "Core nodes", "Layer health"});
  lv->addWidget(layer_table_);
  v->addWidget(layer_box);

  auto anom_box = new QGroupBox(QStringLiteral("Anomalies"));
  auto av = new QVBoxLayout(anom_box);
  anomaly_list_ = new QListWidget();
  anomaly_list_->setWordWrap(true);
  av->addWidget(anomaly_list_);
  v->addWidget(anom_box, 1);

  return wrap;
}

QWidget * MonitorWidget::buildLog() {
  auto w = new QWidget();
  auto v = new QVBoxLayout(w);

  auto row = new QHBoxLayout();
  row->addWidget(new QLabel(QStringLiteral("Level:")));
  log_level_cb_ = new QComboBox();
  log_level_cb_->addItems({QStringLiteral("All"), QStringLiteral("WARN+"), QStringLiteral("ERROR only")});
  row->addWidget(log_level_cb_);
  row->addWidget(new QLabel(QStringLiteral("Source:")));
  log_source_cb_ = new QComboBox();
  row->addWidget(log_source_cb_);
  log_count_lbl_ = new QLabel(QStringLiteral(""));
  row->addWidget(log_count_lbl_);
  row->addStretch();
  log_save_btn_ = new QPushButton(QStringLiteral("Save"));
  row->addWidget(log_save_btn_);
  v->addLayout(row);
  connect(log_save_btn_, &QPushButton::clicked, this, &MonitorWidget::onSaveLog);
  connect(log_level_cb_, qOverload<int>(&QComboBox::currentIndexChanged),
          this, &MonitorWidget::onLogFilterChanged);
  connect(log_source_cb_, qOverload<int>(&QComboBox::currentIndexChanged),
          this, &MonitorWidget::onLogFilterChanged);

  milestone_lbl_ = new QLabel(QStringLiteral("Milestones --"));
  milestone_lbl_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  milestone_lbl_->setStyleSheet(QStringLiteral("color:#bbb;"));
  v->addWidget(milestone_lbl_);

  log_view_ = new QPlainTextEdit();
  log_view_->setReadOnly(true);
  log_view_->setMaximumBlockCount(2000);
  QFont mono(QStringLiteral("Monospace"));
  mono.setStyleHint(QFont::TypeWriter);
  log_view_->setFont(mono);
  v->addWidget(log_view_, 1);
  return w;
}

QWidget * MonitorWidget::buildSensors() {
  auto w = new QWidget();
  auto v = new QVBoxLayout(w);
  sensor_table_ = makeTable({"Sensor", "Topic", "Status"});
  sensor_table_->setRowCount(static_cast<int>(sensors_.size()));
  for (int i = 0; i < static_cast<int>(sensors_.size()); ++i) {
    auto & s = sensors_[i];
    sensor_table_->setItem(i, 0, new QTableWidgetItem(s.label));
    sensor_table_->setItem(i, 1, new QTableWidgetItem(s.topic));
    s.cell = new QLabel(QStringLiteral("no message received"));
    s.cell->setTextInteractionFlags(Qt::TextSelectableByMouse);
    sensor_table_->setCellWidget(i, 2, s.cell);
  }
  v->addWidget(sensor_table_, 1);
  // H1：传感器 no-data/stale 汇总（本页底部，不堆 Overview）
  sensor_issue_lbl_ = new QLabel(QStringLiteral("all ok"));
  sensor_issue_lbl_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  sensor_issue_lbl_->setWordWrap(true);
  v->addWidget(sensor_issue_lbl_);
  return w;
}

QWidget * MonitorWidget::buildJoints() {
  auto w = new QWidget();
  auto v = new QVBoxLayout(w);
  auto row = new QHBoxLayout();
  row->addWidget(new QLabel(QStringLiteral("Group:")));
  joint_group_cb_ = new QComboBox();
  for (const auto & g : joint_groups_) {
    joint_group_cb_->addItem(g.name);
  }
  row->addWidget(joint_group_cb_);
  row->addStretch();
  v->addLayout(row);
  connect(joint_group_cb_, qOverload<int>(&QComboBox::currentIndexChanged),
          this, &MonitorWidget::onJointGroupChanged);
  joint_table_ = makeTable({"Joint", "Position", "Velocity", "Limits", "Flags"});
  v->addWidget(joint_table_);
  return w;
}

// ── 层页 UI 构建：All-nodes 一览 + 节点详情（表格 + 下拉 + 详情文本框 + 操作）──
QWidget * MonitorWidget::buildLayerPage(int layer_idx) {
  const LayerSpec & spec = kLayers[layer_idx];
  auto wrap = new QWidget();
  auto v = new QVBoxLayout(wrap);
  v->setSpacing(6);

  // 层健康行 + Restart
  auto hl_row = new QHBoxLayout();
  hl_row->addWidget(new QLabel(QStringLiteral("Layer health:")));
  auto * health_lbl = new QLabel(QStringLiteral("--"));
  health_lbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
  health_lbl->setStyleSheet(QStringLiteral("color:#bbb;"));
  hl_row->addWidget(health_lbl, 1);
  auto * restart_btn = new QPushButton(QStringLiteral("Restart Layer"));
  restart_btn->setToolTip(
    QStringLiteral("SIGKILL this layer's container; launch respawn (B3) brings it back"));
  restart_btn->setEnabled(!spec.restart_procs.empty());
  hl_row->addWidget(restart_btn);
  v->addLayout(hl_row);

  // 节点下拉：index 0 = "All nodes"；其余 = 节点详情
  auto nb_row = new QHBoxLayout();
  nb_row->addWidget(new QLabel(QStringLiteral("Node:")));
  auto * node_cb = new QComboBox();
  node_cb->addItem(QStringLiteral("All nodes (this layer)"));
  nb_row->addWidget(node_cb, 1);
  v->addLayout(nb_row);

  // "All nodes" 一览表
  auto * all_table = makeTable({"Node", "Role", "Status"});

  // 节点详情：QTabWidget 子页。每页 = 表格（概览）+ 下拉（选具体项）+ 文本框（详情打印）
  auto * tabs = new QTabWidget();
  tabs->setDocumentMode(true);
  QFont mono(QStringLiteral("Monospace"));
  mono.setStyleHint(QFont::TypeWriter);

  // Publishes：表格 + 话题下拉 + 详情
  auto * pub_w = new QWidget();
  auto * pub_lay = new QVBoxLayout(pub_w);
  pub_lay->setContentsMargins(2, 2, 2, 2);
  auto * pub_table = makeTable({"Topic", "Type", "Rate", "Age", "Peers"});
  pub_lay->addWidget(pub_table, 3);
  auto * pub_sel_row = new QHBoxLayout();
  pub_sel_row->addWidget(new QLabel(QStringLiteral("Topic:")));
  auto * pub_sel = new QComboBox();
  pub_sel_row->addWidget(pub_sel, 1);
  pub_lay->addLayout(pub_sel_row);
  auto * pub_detail = new QPlainTextEdit();
  pub_detail->setReadOnly(true);
  pub_detail->setFont(mono);
  pub_lay->addWidget(pub_detail, 2);
  tabs->addTab(pub_w, QStringLiteral("Publishes"));

  // Subscribes
  auto * sub_w = new QWidget();
  auto * sub_lay = new QVBoxLayout(sub_w);
  sub_lay->setContentsMargins(2, 2, 2, 2);
  auto * sub_table = makeTable({"Topic", "Type", "Rate", "Age", "Peers"});
  sub_lay->addWidget(sub_table, 3);
  auto * sub_sel_row = new QHBoxLayout();
  sub_sel_row->addWidget(new QLabel(QStringLiteral("Topic:")));
  auto * sub_sel = new QComboBox();
  sub_sel_row->addWidget(sub_sel, 1);
  sub_lay->addLayout(sub_sel_row);
  auto * sub_detail = new QPlainTextEdit();
  sub_detail->setReadOnly(true);
  sub_detail->setFont(mono);
  sub_lay->addWidget(sub_detail, 2);
  tabs->addTab(sub_w, QStringLiteral("Subscribes"));

  // Services：表格 + 下拉 + 详情 + Call（仅 Empty）
  auto * svc_w = new QWidget();
  auto * svc_lay = new QVBoxLayout(svc_w);
  svc_lay->setContentsMargins(2, 2, 2, 2);
  auto * svc_table = makeTable({"Service", "Type"});
  svc_lay->addWidget(svc_table, 3);
  auto * svc_sel_row = new QHBoxLayout();
  svc_sel_row->addWidget(new QLabel(QStringLiteral("Service:")));
  auto * svc_sel = new QComboBox();
  svc_sel_row->addWidget(svc_sel, 1);
  auto * svc_call_btn = new QPushButton(QStringLiteral("Call"));
  svc_call_btn->setToolTip(QStringLiteral("Call this service (std_srvs/Empty only)"));
  svc_call_btn->setEnabled(false);
  svc_sel_row->addWidget(svc_call_btn);
  svc_lay->addLayout(svc_sel_row);
  auto * svc_detail = new QPlainTextEdit();
  svc_detail->setReadOnly(true);
  svc_detail->setFont(mono);
  svc_lay->addWidget(svc_detail, 2);
  tabs->addTab(svc_w, QStringLiteral("Services"));

  // Parameters：表格 + 下拉 + 详情 + 新值输入 + Apply
  auto * param_w = new QWidget();
  auto * param_lay = new QVBoxLayout(param_w);
  param_lay->setContentsMargins(2, 2, 2, 2);
  auto * param_table = makeTable({"Parameter", "Value"});
  param_lay->addWidget(param_table, 3);
  auto * param_sel_row = new QHBoxLayout();
  param_sel_row->addWidget(new QLabel(QStringLiteral("Parameter:")));
  auto * param_sel = new QComboBox();
  param_sel_row->addWidget(param_sel, 1);
  auto * param_value_edit = new QLineEdit();
  param_value_edit->setPlaceholderText(QStringLiteral("new value"));
  param_sel_row->addWidget(param_value_edit, 1);
  auto * param_apply_btn = new QPushButton(QStringLiteral("Apply"));
  param_apply_btn->setToolTip(QStringLiteral("Set this parameter on the node (SetParameters)"));
  param_apply_btn->setEnabled(false);
  param_sel_row->addWidget(param_apply_btn);
  param_lay->addLayout(param_sel_row);
  auto * param_detail = new QPlainTextEdit();
  param_detail->setReadOnly(true);
  param_detail->setFont(mono);
  param_lay->addWidget(param_detail, 2);
  tabs->addTab(param_w, QStringLiteral("Parameters"));

  // Actions：表格 + 下拉 + 详情
  auto * act_w = new QWidget();
  auto * act_lay = new QVBoxLayout(act_w);
  act_lay->setContentsMargins(2, 2, 2, 2);
  auto * act_table = makeTable({"Action", "Type"});
  act_lay->addWidget(act_table, 3);
  auto * act_sel_row = new QHBoxLayout();
  act_sel_row->addWidget(new QLabel(QStringLiteral("Action:")));
  auto * act_sel = new QComboBox();
  act_sel_row->addWidget(act_sel, 1);
  act_lay->addLayout(act_sel_row);
  auto * act_detail = new QPlainTextEdit();
  act_detail->setReadOnly(true);
  act_detail->setFont(mono);
  act_lay->addWidget(act_detail, 2);
  tabs->addTab(act_w, QStringLiteral("Actions"));

  v->addWidget(all_table);
  v->addWidget(tabs, 1);

  LayerPage page;
  page.spec = &spec;
  page.node_cb_ = node_cb;
  page.layer_health_lbl_ = health_lbl;
  page.all_table_ = all_table;
  page.detail_tabs_ = tabs;
  page.pub_table_ = pub_table;
  page.pub_sel_ = pub_sel;
  page.pub_detail_ = pub_detail;
  page.sub_table_ = sub_table;
  page.sub_sel_ = sub_sel;
  page.sub_detail_ = sub_detail;
  page.svc_table_ = svc_table;
  page.svc_sel_ = svc_sel;
  page.svc_detail_ = svc_detail;
  page.svc_call_btn_ = svc_call_btn;
  page.param_table_ = param_table;
  page.param_sel_ = param_sel;
  page.param_detail_ = param_detail;
  page.param_value_edit_ = param_value_edit;
  page.param_apply_btn_ = param_apply_btn;
  page.act_table_ = act_table;
  page.act_sel_ = act_sel;
  page.act_detail_ = act_detail;
  page.restart_btn_ = restart_btn;
  layer_pages_.push_back(std::move(page));

  const int idx = layer_idx;
  connect(node_cb, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerNodeChanged(idx); });
  connect(restart_btn, &QPushButton::clicked, this,
          [this, idx]() { onLayerRestart(idx); });
  connect(pub_sel, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerSelChanged(idx, 0); });
  connect(sub_sel, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerSelChanged(idx, 1); });
  connect(svc_sel, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerSelChanged(idx, 2); });
  connect(param_sel, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerSelChanged(idx, 3); });
  connect(act_sel, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this, idx](int) { onLayerSelChanged(idx, 4); });
  connect(svc_call_btn, &QPushButton::clicked, this,
          [this, idx]() { onLayerSvcCall(idx); });
  connect(param_apply_btn, &QPushButton::clicked, this,
          [this, idx]() { onLayerParamApply(idx); });
  return wrap;
}

// ── 层页刷新：健康 + 下拉（All/节点）+ 一览表 + 节点详情 ──
void MonitorWidget::refreshLayerPage(int layer_idx) {
  if (layer_idx < 0 || layer_idx >= static_cast<int>(layer_pages_.size())) return;
  LayerPage & page = layer_pages_[layer_idx];
  const LayerSpec & spec = *page.spec;

  // 层健康行
  QStringList hs;
  bool any = false;
  for (const char * t : spec.health_topics) {
    const HealthRow * hr = findHealthRow(health_rows_, QLatin1String(t));
    if (hr) {
      const QColor c = healthColor(*hr);
      hs << QStringLiteral("<span style='color:%1'>%2</span>")
                .arg(c.name(), healthText(*hr).toHtmlEscaped());
      any = true;
    }
  }
  page.layer_health_lbl_->setText(
    any ? hs.join(QStringLiteral("  |  ")) : QStringLiteral("no health topic (normal)"));

  // 节点下拉：index 0 = All nodes；其后 = graph 实时发现的注册表核心节点
  {
    const QString cur = page.node_cb_->currentText();
    page.node_cb_->blockSignals(true);
    page.node_cb_->clear();
    page.node_cb_->addItem(QStringLiteral("All nodes (this layer)"));
    const std::string self = node_->get_name();
    for (const char * n : spec.core_nodes) {
      if (NodeInspector::shortName(n) == self) continue;  // 不探查自身
      if (!graphFullName(detected_nodes_, QLatin1String(n)).isEmpty())
        page.node_cb_->addItem(QLatin1String(n));
    }
    if (page.node_cb_->count() == 1) {
      page.node_cb_->addItem(QStringLiteral("(no core node online)"));
    } else {
      const int idx = page.node_cb_->findText(cur);
      page.node_cb_->setCurrentIndex(idx >= 0 ? idx : 0);
    }
    page.node_cb_->blockSignals(false);
  }

  // 模式分派：index 0 = All nodes 一览；>0 = 节点详情
  if (page.node_cb_->currentIndex() == 0) {
    if (page.selected != "") {
      page.selected = "";
      page.topic_stats_.clear();
      page.view = NodeView();
    }
    page.all_table_->setVisible(true);
    page.detail_tabs_->setVisible(false);
    page.all_table_->setRowCount(static_cast<int>(spec.core_nodes.size()));
    for (int r = 0; r < static_cast<int>(spec.core_nodes.size()); ++r) {
      const char * n = spec.core_nodes[r];
      page.all_table_->setItem(r, 0, new QTableWidgetItem(QLatin1String(n)));
      page.all_table_->setItem(r, 1, new QTableWidgetItem(
        QStringLiteral("%1 layer").arg(QLatin1String(spec.title))));
      const bool found = !graphFullName(detected_nodes_, QLatin1String(n)).isEmpty();
      auto * st = new QTableWidgetItem(found ? QStringLiteral("online")
                                             : QStringLiteral("missing"));
      st->setForeground(QBrush(found ? QColor(60, 180, 80) : QColor(230, 80, 80)));
      page.all_table_->setItem(r, 2, st);
    }
    return;
  }

  // 节点详情模式
  page.all_table_->setVisible(false);
  page.detail_tabs_->setVisible(true);

  const QString short_name = page.node_cb_->currentText();
  const QString full = graphFullName(detected_nodes_, short_name);
  const std::string full_s = full.toStdString();
  if (full_s != page.selected) {
    page.selected = full_s;
    page.topic_stats_.clear();
    page.view = NodeView();
    if (!full_s.empty()) {
      page.view = inspector_->inspectNode(full_s);
      // 为发布/订阅话题建 TopicStatus 订阅（频率/间隔优先）
      for (const auto & p : page.view.pubs) {
        TopicStat ts;
        ts.topic = p.topic;
        ts.type = p.type;
        ts.is_pub = true;
        ts.sub = node_->create_generic_subscription(
          p.topic, p.type, rclcpp::QoS(1),
          [st = ts.st](std::shared_ptr<rclcpp::SerializedMessage>) { st->touch(); });
        page.topic_stats_.push_back(std::move(ts));
      }
      for (const auto & p : page.view.subs) {
        TopicStat ts;
        ts.topic = p.topic;
        ts.type = p.type;
        ts.is_pub = false;
        ts.sub = node_->create_generic_subscription(
          p.topic, p.type, rclcpp::QoS(1),
          [st = ts.st](std::shared_ptr<rclcpp::SerializedMessage>) { st->touch(); });
        page.topic_stats_.push_back(std::move(ts));
      }
      page.view.params_ok = false;
      page.view.params.clear();
      inspector_->fetchParamsAsync(full_s, &page.view);
    }
  }
  renderNodeDetails(layer_idx);
}

// ── 渲染节点详情：5 个表格 + 下拉 + 详情文本框 ──
void MonitorWidget::renderNodeDetails(int layer_idx) {
  LayerPage & page = layer_pages_[layer_idx];
  const NodeView & v = page.view;

  // 话题统计查找
  auto findStat = [&page](const std::string & topic, bool is_pub) -> const TopicStat * {
    for (const auto & ts : page.topic_stats_) {
      if (ts.is_pub == is_pub && ts.topic == topic) return &ts;
    }
    return nullptr;
  };

  // Publishes 表格
  page.pub_table_->setRowCount(static_cast<int>(v.pubs.size()));
  for (int i = 0; i < static_cast<int>(v.pubs.size()); ++i) {
    const auto & p = v.pubs[i];
    page.pub_table_->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(p.topic)));
    page.pub_table_->setItem(i, 1, new QTableWidgetItem(QString::fromStdString(p.type)));
    const TopicStat * ts = findStat(p.topic, true);
    page.pub_table_->setItem(i, 2, new QTableWidgetItem(
      ts && ts->st->rateHz() >= 0.0 ? QString::number(ts->st->rateHz(), 'f', 1) : QStringLiteral("-")));
    page.pub_table_->setItem(i, 3, new QTableWidgetItem(
      ts && ts->st->ageSeconds() >= 0.0 ? QString::number(ts->st->ageSeconds(), 'f', 1)
                                       : QStringLiteral("-")));
    page.pub_table_->setItem(i, 4, new QTableWidgetItem(QString::fromStdString(p.peer)));
  }
  // Publishes 话题下拉（保持选择）
  {
    const QString cur = page.pub_sel_->currentText();
    page.pub_sel_->blockSignals(true);
    page.pub_sel_->clear();
    for (const auto & p : v.pubs) page.pub_sel_->addItem(QString::fromStdString(p.topic));
    if (page.pub_sel_->count() == 0) page.pub_sel_->addItem(QStringLiteral("(none)"));
    else {
      const int i = page.pub_sel_->findText(cur);
      page.pub_sel_->setCurrentIndex(i >= 0 ? i : 0);
    }
    page.pub_sel_->blockSignals(false);
  }
  renderTopicDetail(page.pub_detail_, page.pub_sel_->currentText(), true, page);

  // Subscribes 表格 + 下拉
  page.sub_table_->setRowCount(static_cast<int>(v.subs.size()));
  for (int i = 0; i < static_cast<int>(v.subs.size()); ++i) {
    const auto & p = v.subs[i];
    page.sub_table_->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(p.topic)));
    page.sub_table_->setItem(i, 1, new QTableWidgetItem(QString::fromStdString(p.type)));
    const TopicStat * ts = findStat(p.topic, false);
    page.sub_table_->setItem(i, 2, new QTableWidgetItem(
      ts && ts->st->rateHz() >= 0.0 ? QString::number(ts->st->rateHz(), 'f', 1) : QStringLiteral("-")));
    page.sub_table_->setItem(i, 3, new QTableWidgetItem(
      ts && ts->st->ageSeconds() >= 0.0 ? QString::number(ts->st->ageSeconds(), 'f', 1)
                                       : QStringLiteral("-")));
    page.sub_table_->setItem(i, 4, new QTableWidgetItem(QString::fromStdString(p.peer)));
  }
  {
    const QString cur = page.sub_sel_->currentText();
    page.sub_sel_->blockSignals(true);
    page.sub_sel_->clear();
    for (const auto & p : v.subs) page.sub_sel_->addItem(QString::fromStdString(p.topic));
    if (page.sub_sel_->count() == 0) page.sub_sel_->addItem(QStringLiteral("(none)"));
    else {
      const int i = page.sub_sel_->findText(cur);
      page.sub_sel_->setCurrentIndex(i >= 0 ? i : 0);
    }
    page.sub_sel_->blockSignals(false);
  }
  renderTopicDetail(page.sub_detail_, page.sub_sel_->currentText(), false, page);

  // Services 表格 + 下拉 + Call
  page.svc_table_->setRowCount(static_cast<int>(v.services.size()));
  for (int i = 0; i < static_cast<int>(v.services.size()); ++i) {
    page.svc_table_->setItem(i, 0, new QTableWidgetItem(
      QString::fromStdString(v.services[i].first)));
    page.svc_table_->setItem(i, 1, new QTableWidgetItem(
      QString::fromStdString(v.services[i].second)));
  }
  {
    const QString cur = page.svc_sel_->currentText();
    page.svc_sel_->blockSignals(true);
    page.svc_sel_->clear();
    for (const auto & s : v.services) page.svc_sel_->addItem(QString::fromStdString(s.first));
    if (page.svc_sel_->count() == 0) page.svc_sel_->addItem(QStringLiteral("(none)"));
    else {
      const int i = page.svc_sel_->findText(cur);
      page.svc_sel_->setCurrentIndex(i >= 0 ? i : 0);
    }
    page.svc_sel_->blockSignals(false);
  }
  {
    // Call 仅对 std_srvs/Empty 启用
    const QString sel = page.svc_sel_->currentText();
    QString type;
    for (const auto & s : v.services) {
      if (QString::fromStdString(s.first) == sel) { type = QString::fromStdString(s.second); break; }
    }
    const bool empty = (type == QStringLiteral("std_srvs/srv/Empty"));
    page.svc_call_btn_->setEnabled(empty);
    QStringList lines;
    lines << QStringLiteral("service: ") + sel;
    lines << QStringLiteral("type:    ") + type;
    lines << QStringLiteral("action:  ") + (empty ? QStringLiteral("Call (std_srvs/Empty)")
                                                  : QStringLiteral("read-only (non-Empty service)"));
    page.svc_detail_->setPlainText(lines.join(QStringLiteral("\n")));
  }

  // Parameters 表格 + 下拉 + Apply
  page.param_table_->setRowCount(static_cast<int>(v.params.size()));
  for (int i = 0; i < static_cast<int>(v.params.size()); ++i) {
    page.param_table_->setItem(i, 0, new QTableWidgetItem(
      QString::fromStdString(v.params[i].first)));
    page.param_table_->setItem(i, 1, new QTableWidgetItem(
      QString::fromStdString(v.params[i].second)));
  }
  {
    const QString cur = page.param_sel_->currentText();
    page.param_sel_->blockSignals(true);
    page.param_sel_->clear();
    for (const auto & p : v.params) page.param_sel_->addItem(QString::fromStdString(p.first));
    if (page.param_sel_->count() == 0) page.param_sel_->addItem(QStringLiteral("(none)"));
    else {
      const int i = page.param_sel_->findText(cur);
      page.param_sel_->setCurrentIndex(i >= 0 ? i : 0);
    }
    page.param_sel_->blockSignals(false);
  }
  {
    const QString sel = page.param_sel_->currentText();
    QString value;
    for (const auto & p : v.params) {
      if (QString::fromStdString(p.first) == sel) { value = QString::fromStdString(p.second); break; }
    }
    const bool have = !sel.isEmpty() && sel != QStringLiteral("(none)");
    page.param_apply_btn_->setEnabled(have && !page.selected.empty());
    QStringList lines;
    if (!v.params_ok && v.params.empty()) {
      lines << QStringLiteral("(querying, or no parameter service - normal for algorithm layer)");
    } else {
      lines << QStringLiteral("parameter: ") + sel;
      lines << QStringLiteral("value:     ") + value;
      if (have) {
        lines << QStringLiteral("edit:      type a new value and press Apply (SetParameters)");
      }
    }
    page.param_detail_->setPlainText(lines.join(QStringLiteral("\n")));
  }

  // Actions 表格 + 下拉
  page.act_table_->setRowCount(static_cast<int>(v.actions.size()));
  for (int i = 0; i < static_cast<int>(v.actions.size()); ++i) {
    page.act_table_->setItem(i, 0, new QTableWidgetItem(
      QString::fromStdString(v.actions[i].first)));
    page.act_table_->setItem(i, 1, new QTableWidgetItem(
      QString::fromStdString(v.actions[i].second)));
  }
  {
    const QString cur = page.act_sel_->currentText();
    page.act_sel_->blockSignals(true);
    page.act_sel_->clear();
    for (const auto & a : v.actions) page.act_sel_->addItem(QString::fromStdString(a.first));
    if (page.act_sel_->count() == 0) page.act_sel_->addItem(QStringLiteral("(none)"));
    else {
      const int i = page.act_sel_->findText(cur);
      page.act_sel_->setCurrentIndex(i >= 0 ? i : 0);
    }
    page.act_sel_->blockSignals(false);
  }
  {
    const QString sel = page.act_sel_->currentText();
    QString type;
    for (const auto & a : v.actions) {
      if (QString::fromStdString(a.first) == sel) { type = QString::fromStdString(a.second); break; }
    }
    page.act_detail_->setPlainText(
      QStringLiteral("action: ") + sel + QStringLiteral("\ntype:   ") + type);
  }
}

// 话题详情：文本框打印（频率/间隔/对端优先，参考 hmi_algorithm 全量重写）
void MonitorWidget::renderTopicDetail(QPlainTextEdit * view, const QString & topic,
                                      bool is_pub, const LayerPage & page) {
  if (!view) return;
  if (topic.isEmpty() || topic == QStringLiteral("(none)")) {
    view->setPlainText(QStringLiteral("(none)"));
    return;
  }
  QStringList lines;
  lines << QStringLiteral("topic: ") + topic;
  const NodeView & v = page.view;
  for (const auto & p : (is_pub ? v.pubs : v.subs)) {
    if (QString::fromStdString(p.topic) == topic) {
      lines << QStringLiteral("type:  ") + QString::fromStdString(p.type);
      lines << QStringLiteral("role:  ") + (is_pub ? QStringLiteral("publish (")
                                                   : QStringLiteral("subscribe ("))
            + QString::fromStdString(p.peer) + QStringLiteral(")");
      break;
    }
  }
  for (const auto & ts : page.topic_stats_) {
    if (ts.is_pub == is_pub && QString::fromStdString(ts.topic) == topic) {
      lines << QStringLiteral("rate:  ")
            + (ts.st->rateHz() >= 0.0 ? QString::number(ts.st->rateHz(), 'f', 2) + QStringLiteral(" Hz")
                                     : QStringLiteral("n/a"));
      lines << QStringLiteral("age:   ")
            + (ts.st->ageSeconds() >= 0.0 ? QString::number(ts.st->ageSeconds(), 'f', 2) + QStringLiteral(" s")
                                         : QStringLiteral("n/a"));
      lines << QStringLiteral("frames: ") + QString::number(ts.st->count);
      break;
    }
  }
  view->setPlainText(lines.join(QStringLiteral("\n")));
}

void MonitorWidget::onLayerNodeChanged(int layer_idx) {
  refreshLayerPage(layer_idx);
}

void MonitorWidget::onLayerSelChanged(int layer_idx, int which) {
  if (layer_idx < 0 || layer_idx >= static_cast<int>(layer_pages_.size())) return;
  LayerPage & page = layer_pages_[layer_idx];
  switch (which) {
    case 0: renderTopicDetail(page.pub_detail_, page.pub_sel_->currentText(), true, page); break;
    case 1: renderTopicDetail(page.sub_detail_, page.sub_sel_->currentText(), false, page); break;
    case 2: renderNodeDetails(layer_idx); break;   // 服务下拉变化 → 重渲染（更新 Call 状态）
    case 3: renderNodeDetails(layer_idx); break;   // 参数下拉变化 → 重渲染（更新 Apply 状态）
    case 4: renderNodeDetails(layer_idx); break;   // action 下拉变化
    default: break;
  }
}

void MonitorWidget::onLayerSvcCall(int layer_idx) {
  if (layer_idx < 0 || layer_idx >= static_cast<int>(layer_pages_.size())) return;
  LayerPage & page = layer_pages_[layer_idx];
  if (page.selected.empty()) return;
  const QString sel = page.svc_sel_->currentText();
  if (sel.isEmpty() || sel == QStringLiteral("(none)")) return;
  // 仅 Empty 服务可调用
  QString type;
  for (const auto & s : page.view.services) {
    if (QString::fromStdString(s.first) == sel) { type = QString::fromStdString(s.second); break; }
  }
  if (type != QStringLiteral("std_srvs/srv/Empty")) return;
  if (!page.empty_cli_) {
    page.empty_cli_ = node_->create_client<std_srvs::srv::Empty>(sel.toStdString());
  }
  if (!page.empty_cli_->service_is_ready()) {
    RCLCPP_WARN(node_->get_logger(), "monitor: service %s not ready (Call skipped)",
                sel.toStdString().c_str());
    return;
  }
  auto req = std::make_shared<std_srvs::srv::Empty::Request>();
  page.empty_cli_->async_send_request(req);
  RCLCPP_INFO(node_->get_logger(), "monitor: called Empty service %s", sel.toStdString().c_str());
}

void MonitorWidget::onLayerParamApply(int layer_idx) {
  if (layer_idx < 0 || layer_idx >= static_cast<int>(layer_pages_.size())) return;
  LayerPage & page = layer_pages_[layer_idx];
  if (page.selected.empty()) return;
  const QString sel = page.param_sel_->currentText();
  if (sel.isEmpty() || sel == QStringLiteral("(none)")) return;
  const QString new_val = page.param_value_edit_->text().trimmed();
  if (new_val.isEmpty()) return;
  // 原值推断类型（bool/int/double/string 最简单判断）
  rcl_interfaces::msg::ParameterValue pv;
  const QString & s = new_val;
  if (s == QStringLiteral("true") || s == QStringLiteral("false")) {
    pv.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
    pv.bool_value = (s == QStringLiteral("true"));
  } else {
    bool int_ok = false;
    const long long iv = s.toLongLong(&int_ok);
    if (int_ok) {
      pv.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
      pv.integer_value = iv;
    } else {
      bool dbl_ok = false;
      const double dv = s.toDouble(&dbl_ok);
      if (dbl_ok) {
        pv.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
        pv.double_value = dv;
      } else {
        pv.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
        pv.string_value = new_val.toStdString();
      }
    }
  }
  if (!page.set_params_cli_) {
    page.set_params_cli_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      page.selected + "/set_parameters");
  }
  if (!page.set_params_cli_->service_is_ready()) {
    RCLCPP_WARN(node_->get_logger(), "monitor: set_parameters on %s not ready (Apply skipped)",
                page.selected.c_str());
    return;
  }
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter param;
  param.name = sel.toStdString();
  param.value = pv;
  req->parameters.push_back(std::move(param));
  page.set_params_cli_->async_send_request(req);
  RCLCPP_INFO(node_->get_logger(), "monitor: set %s=%s on %s",
              sel.toStdString().c_str(), new_val.toStdString().c_str(), page.selected.c_str());
}

void MonitorWidget::onLayerRestart(int layer_idx) {
  if (layer_idx < 0 || layer_idx >= static_cast<int>(layer_pages_.size())) return;
  const LayerSpec & spec = *layer_pages_[layer_idx].spec;
  if (spec.restart_procs.empty()) return;
  for (const char * pat : spec.restart_procs) {
    // 字符类（CLAUDE 坑 11）：pkill -f 模式含字符类不会自匹配本进程命令行。
    QString pattern = QLatin1String(pat);
    if (!pattern.isEmpty() && pattern.size() > 1) {
      const QChar first = pattern.at(0);
      pattern = QStringLiteral("[%1]%2").arg(first).arg(pattern.mid(1));
    }
    RCLCPP_WARN(node_->get_logger(), "monitor: restarting layer '%s' via pkill -f %s",
                spec.id, pattern.toStdString().c_str());
    QProcess::startDetached(QStringLiteral("pkill"), QStringList{
      QStringLiteral("-f"), pattern});
  }
}

// ============================================================
// Periodic refresh
// ============================================================
void MonitorWidget::onRefresh() {
  clock_recent_ = clock_seen_ &&
    (std::chrono::steady_clock::now() - clock_last_) < std::chrono::seconds(2);

  // Hysteresis: only flip RUNNING → PAUSED after 6 consecutive 500 ms refreshes
  // (~3 s) without a fresh /clock, so a momentarily stalling clock on a loaded
  // machine does not flicker the indicator. Any /clock tick resets both (onClock).
  if (clock_recent_) {
    sim_state_ = SimState::Running;
    stall_count_ = 0;
  } else if (sim_state_ == SimState::Running) {
    if (++stall_count_ >= 6) {
      sim_state_ = SimState::Paused;
    }
  }

  refreshOverview();
  refreshLog();
  refreshSensors();
  refreshJoints();
  for (int i = 0; i < static_cast<int>(layer_pages_.size()); ++i) {
    refreshLayerPage(i);
  }

  if (++summary_counter_ % 10 == 0) {
    int active = 0;
    for (const auto & s : ctrl_states_) if (s == "active") ++active;
    int alive = 0;
    for (const auto & s : sensors_) if (s.st.count > 0 && s.st.ageSeconds() < 3.0) ++alive;
    RCLCPP_INFO(node_->get_logger(),
                "monitor: sim=%s ctrl=%d/%zu active nodes=%zu sensors=%d/%zu alive js=%.1fHz",
                clock_recent_ ? "RUNNING" : (clock_seen_ ? "PAUSED" : "NO_CLOCK"),
                active, ctrl_names_.size(), detected_nodes_.size(),
                alive, sensors_.size(),
                js_st_.rateHz() >= 0.0 ? js_st_.rateHz() : 0.0);
  }
}

void MonitorWidget::refreshOverview() {
  // ── Sim status bar — background color reflects state ──
  {
    const char * text = "NO CLOCK";
    const char * bg = "#a33";
    switch (sim_state_) {
      case SimState::Running: text = "RUNNING"; bg = "#2e7d32"; break;
      case SimState::Paused:  text = "PAUSED";  bg = "#b08a1e"; break;
      default: break;
    }
    QString label = QStringLiteral("\u25CF %1").arg(QLatin1String(text));
    if (sim_state_ == SimState::Running)
      label += QStringLiteral("  t=%1 s").arg(sim_sec_, 0, 'f', 2);
    sim_status_lbl_->setText(label);
    sim_status_lbl_->setStyleSheet(
      QStringLiteral("color:#fff; background:%1; padding:4px 10px; border-radius:3px;")
        .arg(QLatin1String(bg)));
  }

  // ── Stats line ──
  {
    const double r = js_st_.rateHz();
    QString js = r >= 0.0 ? QStringLiteral("%1 Hz").arg(r, 0, 'f', 1)
                          : QStringLiteral("no data");
    int active = 0;
    for (const auto & s : ctrl_states_) if (s == "active") ++active;
    stat_line_lbl_->setText(QStringLiteral("js %1 | nodes %2 | controllers %3/%4 active")
      .arg(js).arg(detected_nodes_.size()).arg(active).arg(ctrl_names_.size()));
  }

  refreshHealth();

  if (controllers_ok_) {
    ctrl_table_->setRowCount(static_cast<int>(ctrl_names_.size()));
    for (int i = 0; i < static_cast<int>(ctrl_names_.size()); ++i) {
      const QString state = QString::fromStdString(ctrl_states_[i]);
      auto * n = new QTableWidgetItem(QString::fromStdString(ctrl_names_[i]));
      auto * st = new QTableWidgetItem(state);
      auto * ty = new QTableWidgetItem(QString::fromStdString(ctrl_types_[i]));
      const QColor c = state == QLatin1String("active") ? QColor(60, 180, 80)
        : (state == QLatin1String("configured") || state == QLatin1String("inactive"))
            ? QColor(230, 190, 60) : QColor(230, 80, 80);
      st->setForeground(QBrush(c));
      ctrl_table_->setItem(i, 0, n);
      ctrl_table_->setItem(i, 1, st);
      ctrl_table_->setItem(i, 2, ty);
    }
  } else {
    ctrl_table_->setRowCount(1);
    ctrl_table_->setItem(0, 0, new QTableWidgetItem(QStringLiteral("controller_manager")));
    auto * st = new QTableWidgetItem(QStringLiteral("not reachable"));
    st->setForeground(QBrush(QColor(230, 80, 80)));
    ctrl_table_->setItem(0, 1, st);
    ctrl_table_->setItem(0, 2, new QTableWidgetItem(QStringLiteral("—")));
  }

  // ── 各层情况表：层 | 核心节点在线/期望 | 层健康 ──
  layer_table_->setRowCount(static_cast<int>(kLayerCount));
  for (int i = 0; i < static_cast<int>(kLayerCount); ++i) {
    const LayerSpec & spec = kLayers[i];
    layer_table_->setItem(i, 0, new QTableWidgetItem(QLatin1String(spec.title)));

    int online = 0;
    for (const char * n : spec.core_nodes) {
      if (!graphFullName(detected_nodes_, QLatin1String(n)).isEmpty()) ++online;
    }
    auto * core = new QTableWidgetItem(QStringLiteral("%1/%2").arg(online)
      .arg(static_cast<int>(spec.core_nodes.size())));
    core->setForeground(QBrush(online == static_cast<int>(spec.core_nodes.size())
      ? QColor(60, 180, 80) : QColor(230, 190, 60)));
    layer_table_->setItem(i, 1, core);

    // 层健康：聚合该层健康话题（无健康话题 → "none"）；用 QLabel setCellWidget 渲染
    QStringList hs;
    QColor color(136, 136, 136);
    bool any = false;
    for (const char * t : spec.health_topics) {
      const HealthRow * hr = findHealthRow(health_rows_, QLatin1String(t));
      if (hr) {
        hs << healthText(*hr);
        color = healthColor(*hr);
        any = true;
      }
    }
    auto * cell = new QLabel(any ? hs.join(QStringLiteral(" | "))
                                 : QStringLiteral("none (normal)"));
    cell->setTextInteractionFlags(Qt::TextSelectableByMouse);
    if (any) cell->setStyleSheet(QStringLiteral("color:%1;").arg(color.name()));
    layer_table_->setCellWidget(i, 2, cell);
  }

  // ── Sim control buttons — gated on service availability + sim state ──
  if (sim_ctl_) {
    const bool ready = sim_ctl_->servicesReady();
    btn_pause_->setEnabled(ready && sim_state_ == SimState::Running);
    btn_continue_->setEnabled(ready && sim_state_ == SimState::Paused);
    btn_reset_sim_->setEnabled(ready);
    btn_reset_world_->setEnabled(ready);
  }

  updateNotables();
}

void MonitorWidget::refreshHealth() {
  // X1（A 档）：Overview 只展示控制层 + 物理层健康（感知层在 Perception 页，
  // 符合"Overview 不出现感知内容"的用户要求）。
  if (!health_lbl_) return;
  QStringList parts;
  for (const auto & h : health_rows_) {
    if (h.name == QLatin1String("perception")) continue;  // 感知层健康不进 Overview
    const QColor c = healthColor(h);
    parts << QStringLiteral("<span style='color:%1'><b>%2</b> %3</span>")
                 .arg(c.name(), h.name, healthText(h).toHtmlEscaped());
  }
  health_lbl_->setText(QStringLiteral("Health: ") + parts.join(QStringLiteral("  |  ")));
}

// ============================================================
// Layer pages
// ============================================================


void MonitorWidget::updateNotables() {
  anomaly_list_->clear();

  for (int i = 0; i < static_cast<int>(ctrl_states_.size()); ++i) {
    if (ctrl_states_[i] != "active") {
      addAnomaly(QStringLiteral("controller %1: state=%2")
        .arg(QString::fromStdString(ctrl_names_[i]), QString::fromStdString(ctrl_states_[i])),
        QStringLiteral("#ec6"));
    }
  }
  // 核心节点缺失：层注册表驱动（可选层缺失不报红，黄提示由层表展示）
  for (const auto & spec : kLayers) {
    for (const char * cn : spec.core_nodes) {
      const bool found = !graphFullName(detected_nodes_, QLatin1String(cn)).isEmpty();
      if (!found && !spec.optional) {
        addAnomaly(QStringLiteral("node missing: %1 (%2 layer)")
                     .arg(QLatin1String(cn), QLatin1String(spec.title)),
                   QStringLiteral("#e77"));
      }
    }
  }
  // H1：传感器 no-data/stale 已移至 Sensors 标签页底部汇总（refreshSensors）。
  const auto now = std::chrono::steady_clock::now();
  const bool js_fresh = js_st_.count > 0 && js_st_.ageSeconds() < 3.0;
  if (js_st_.count > 0 && !js_fresh) {
    addAnomaly(QStringLiteral("/joint_states stale (%1s)").arg(js_st_.ageSeconds(), 0, 'f', 1),
               QStringLiteral("#ec6"));
  }
  if (js_fresh && js_) {
    for (size_t i = 0; i < js_->name.size() && i < js_->position.size(); ++i) {
      if (std::isnan(js_->position[i])) {
        addAnomaly(QStringLiteral("NaN joint: %1").arg(QString::fromStdString(js_->name[i])),
                   QStringLiteral("#ec6"));
      }
    }
  }
  // X1（A 档）：各层健康话题——降级/断流/急停结构化状态（语义见 health_parse.hpp）。
  for (const auto & h : health_rows_) {
    if (h.st.count == 0) {
      const double since_sub = std::chrono::duration<double>(now - h.subscribed_at).count();
      if (since_sub > 10.0)
        addAnomaly(QStringLiteral("health missing: %1").arg(h.name),
                   QStringLiteral("#e77"));
      continue;
    }
    switch (parseHealthState(h.status)) {
      case HealthState::Stale:
        addAnomaly(QStringLiteral("stale: %1 (%2)")
                     .arg(h.name, QString::fromStdString(healthStateDetail(h.status))),
                   QStringLiteral("#e77"));
        break;
      case HealthState::NoCmdSub:
        addAnomaly(QStringLiteral("no cmd subscriber: %1 (%2)")
                     .arg(h.name, QString::fromStdString(healthStateDetail(h.status))),
                   QStringLiteral("#ec6"));
        break;
      case HealthState::EStop:
        addAnomaly(QStringLiteral("plant e-stop: %1 (%2)")
                     .arg(h.name, QString::fromStdString(healthStateDetail(h.status))),
                   QStringLiteral("#e77"));
        break;
      case HealthState::Unavailable:
        addAnomaly(QStringLiteral("perception unavailable: %1 (%2)")
                     .arg(h.name, QString::fromStdString(h.status)),
                   QStringLiteral("#ec6"));
        break;
      default: break;  // OK / Awaiting / Unknown 不构成异常
    }
  }
  // H2：list_controllers 连续失败升级为醒目告警。
  if (poll_fail_count_ >= 3) {
    addAnomaly(QStringLiteral("controller_manager unreachable (%1 consecutive failures)")
                 .arg(poll_fail_count_),
               QStringLiteral("#e77"));
  }
  for (auto it = notable_.rbegin(); it != notable_.rend(); ++it) {
    addAnomaly(QStringLiteral("%1 %2: %3")
      .arg(levelName(it->level), it->source, it->text.left(180)),
      it->level >= 40 ? QStringLiteral("#e77") : QStringLiteral("#ec6"));
  }
}

void MonitorWidget::addAnomaly(const QString & text, const QString & color) {
  if (anomaly_list_->count() >= 60) return;
  auto * item = new QListWidgetItem(text);
  item->setForeground(QBrush(QColor(color)));
  anomaly_list_->addItem(item);
}

void MonitorWidget::refreshLog() {
  auto flag = [](bool v) {
    return v ? QStringLiteral("<span style='color:#8d8'>yes</span>")
             : QStringLiteral("<span style='color:#d77'>no</span>");
  };
  milestone_lbl_->setText(
    QStringLiteral("<b>Milestones</b>  robot:%1 | controller_manager:%2 | hardware:%3"
                   "  | controllers_activated:%4 | camera_pub:%5<br>"
                   "<b>Totals</b>  WARN <span style='color:#ec6'>%6</span>"
                   " | ERROR <span style='color:#e77'>%7</span> | log msgs %8")
      .arg(flag(hl_.robot_spawned), flag(hl_.cm_loaded), flag(hl_.hw_ok))
      .arg(hl_.controllers_active)
      .arg(hl_.camera_pub)
      .arg(hl_.warn_total).arg(hl_.error_total)
      .arg(log_total_));

  int ninfo = 0, nwarn = 0, nerr = 0;
  for (const auto & e : log_buf_) {
    if (e.level >= 40) ++nerr;
    else if (e.level >= 30) ++nwarn;
    else if (e.level >= 20) ++ninfo;
  }
  log_count_lbl_->setText(QStringLiteral("INFO %1 | WARN %2 | ERROR %3").arg(ninfo).arg(nwarn).arg(nerr));

  // Source filter combo (preserve selection).
  QString cur = log_source_cb_->currentText();
  QSet<QString> sources;
  for (const auto & e : log_buf_) sources.insert(e.source);
  QStringList sorted = sources.values();
  sorted.sort();
  log_source_cb_->blockSignals(true);
  log_source_cb_->clear();
  log_source_cb_->addItem(QStringLiteral("All"));
  log_source_cb_->addItems(sorted);
  int idx = log_source_cb_->findText(cur);
  log_source_cb_->setCurrentIndex(idx < 0 ? 0 : idx);
  log_source_cb_->blockSignals(false);

  if (!log_dirty_) return;
  log_dirty_ = false;

  log_view_->clear();
  for (const auto & e : visibleLogEntries()) {
    log_view_->appendHtml(logHtml(e));
  }
}

std::vector<LogEntry> MonitorWidget::visibleLogEntries() const {
  int min_level = 0;
  switch (log_level_cb_->currentIndex()) {
    case 1: min_level = 30; break;
    case 2: min_level = 40; break;
    default: break;
  }
  const QString src = log_source_cb_->currentIndex() == 0
    ? QString() : log_source_cb_->currentText();

  std::vector<LogEntry> out;
  for (const auto & e : log_buf_) {
    if (e.level < min_level) continue;
    if (!src.isEmpty() && e.source != src) continue;
    out.push_back(e);
  }
  return out;
}

void MonitorWidget::refreshSensors() {
  for (auto & s : sensors_) {
    if (!s.cell) continue;
    QString color = QStringLiteral("#888");
    if (s.st.count > 0) {
      const double age = s.st.ageSeconds();
      if (age < 3.0) color = QStringLiteral("#8d8");
      else if (age < 10.0) color = QStringLiteral("#ec6");
      else color = QStringLiteral("#e77");
    }
    s.cell->setText(s.st.text());
    s.cell->setStyleSheet(QStringLiteral("color:%1;").arg(color));
  }
  // 问题汇总（H1）：no-data（订阅超 10s 未收到）/ stale（>3s），只在本页展示。
  QStringList issues;
  const auto now = std::chrono::steady_clock::now();
  for (const auto & s : sensors_) {
    if (s.st.count == 0) {
      const double since_sub = std::chrono::duration<double>(now - s.subscribed_at).count();
      if (since_sub > 10.0)
        issues << QStringLiteral("<span style='color:#e77'>no data: %1</span>").arg(s.label);
    } else if (s.st.ageSeconds() > 3.0) {
      issues << QStringLiteral("<span style='color:#ec6'>stale: %1 (%2s)</span>")
                    .arg(s.label).arg(s.st.ageSeconds(), 0, 'f', 1);
    }
  }
  if (sensor_issue_lbl_) {
    sensor_issue_lbl_->setText(issues.isEmpty()
      ? QStringLiteral("all ok") : issues.join(QStringLiteral("<br/>")));
  }
}

void MonitorWidget::refreshJoints() {
  const int gi = joint_group_cb_->currentIndex();
  if (gi < 0 || gi >= static_cast<int>(joint_groups_.size())) return;
  const auto & group = joint_groups_[gi];
  joint_table_->setRowCount(static_cast<int>(group.joints.size()));

  for (int r = 0; r < static_cast<int>(group.joints.size()); ++r) {
    const auto & d = group.joints[r];
    joint_table_->setItem(r, 0, new QTableWidgetItem(d.label));

    bool have = false;
    double pos = 0.0, vel = 0.0;
    if (js_) {
      for (size_t i = 0; i < js_->name.size(); ++i) {
        if (js_->name[i] == d.name) {
          if (i < js_->position.size()) pos = js_->position[i];
          if (i < js_->velocity.size()) vel = js_->velocity[i];
          have = true;
          break;
        }
      }
    }

    if (!have) {
      joint_table_->setItem(r, 1, new QTableWidgetItem(QStringLiteral("—")));
      joint_table_->setItem(r, 2, new QTableWidgetItem(QStringLiteral("—")));
    } else {
      const QString unit = d.is_prismatic ? QStringLiteral("m") : QStringLiteral("rad");
      const QString vunit = d.is_prismatic ? QStringLiteral("m/s") : QStringLiteral("rad/s");
      const bool nan_p = std::isnan(pos);
      const bool nan_v = std::isnan(vel);
      auto * pi = new QTableWidgetItem(
        nan_p ? QStringLiteral("NaN") : QStringLiteral("%1 %2").arg(pos, 0, 'f', 3).arg(unit));
      auto * vi = new QTableWidgetItem(
        nan_v ? QStringLiteral("NaN") : QStringLiteral("%1 %2").arg(vel, 0, 'f', 3).arg(vunit));
      if (nan_p) pi->setForeground(QBrush(QColor(230, 80, 80)));
      if (nan_v) vi->setForeground(QBrush(QColor(230, 80, 80)));
      joint_table_->setItem(r, 1, pi);
      joint_table_->setItem(r, 2, vi);
    }

    if (d.is_velocity) {
      joint_table_->setItem(r, 3, new QTableWidgetItem(QStringLiteral("velocity")));
    } else {
      joint_table_->setItem(r, 3, new QTableWidgetItem(
        QStringLiteral("[%1, %2]").arg(d.lower, 0, 'f', 2).arg(d.upper, 0, 'f', 2)));
    }

    QStringList flags;
    if (have && !d.is_velocity && !std::isnan(pos)) {
      const double range = d.upper - d.lower;
      if (range > 1e-6 &&
          (std::abs(pos - d.lower) < 0.02 * range || std::abs(pos - d.upper) < 0.02 * range)) {
        flags << QStringLiteral("near-limit");
      }
    }
    if (have && std::isnan(pos)) flags << QStringLiteral("NaN");
    auto * fi = new QTableWidgetItem(flags.join(QLatin1Char(' ')));
    if (!flags.isEmpty()) fi->setForeground(QBrush(QColor(230, 190, 60)));
    joint_table_->setItem(r, 4, fi);
  }
}

// ============================================================
// Log helpers
// ============================================================
QString MonitorWidget::logHtml(const LogEntry & e) {
  const QString color = e.level >= 40 ? QStringLiteral("#e77")
    : (e.level >= 30 ? QStringLiteral("#ec6") : QStringLiteral("#999"));
  return QStringLiteral("<span style='color:%1'>[%2]</span> <b>%3</b> %4")
    .arg(color, levelName(e.level), e.source.toHtmlEscaped(), e.text.toHtmlEscaped());
}

QString MonitorWidget::levelName(int level) {
  switch (level) {
    case 10: return QStringLiteral("DEBUG");
    case 20: return QStringLiteral("INFO");
    case 30: return QStringLiteral("WARN");
    case 40: return QStringLiteral("ERROR");
    case 50: return QStringLiteral("FATAL");
    default: return QStringLiteral("?");
  }
}

// ============================================================
// Slots
// ============================================================
void MonitorWidget::onLogFilterChanged() {
  log_dirty_ = true;
  refreshLog();
}

void MonitorWidget::onJointGroupChanged(int /*index*/) {
  refreshJoints();
}

void MonitorWidget::onSimPause() {
  if (sim_ctl_) sim_ctl_->request(SimControl::Action::Pause);
}

void MonitorWidget::onSimContinue() {
  if (sim_ctl_) sim_ctl_->request(SimControl::Action::Continue);
}

void MonitorWidget::onSimResetSim() {
  if (sim_ctl_) sim_ctl_->request(SimControl::Action::ResetSim);
}

void MonitorWidget::onSimResetWorld() {
  if (sim_ctl_) sim_ctl_->request(SimControl::Action::ResetWorld);
}

void MonitorWidget::onSaveLog() {
  const auto entries = visibleLogEntries();
  const QString path = QFileDialog::getSaveFileName(
    this, QStringLiteral("Save log"), QString(),
    QStringLiteral("Log files (*.log);;All files (*)"));
  if (path.isEmpty()) return;

  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
    RCLCPP_WARN(node_->get_logger(), "cannot open %s for writing",
                path.toStdString().c_str());
    return;
  }
  QTextStream out(&f);
  for (const auto & e : entries) {
    out << QStringLiteral("[%1] %2: %3\n")
            .arg(levelName(e.level), e.source, e.text);
  }
  RCLCPP_INFO(node_->get_logger(), "saved %zu log entries to %s",
              entries.size(), path.toStdString().c_str());
}

}  // namespace ylr1d_hmi

