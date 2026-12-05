// 导航系统状态 Widget 实现（NavStatusWidget）：三类节点在线 + 关键数据新鲜度。
#include "ylr1d_hmi/panels/nav_status_widget.hpp"

#include <QGroupBox>
#include <QVBoxLayout>

namespace ylr1d_hmi {

NavStatusWidget::NavStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(std::move(node))
{
  nav2_label_ = new QLabel("nav2 本体: -");
  plan_label_ = new QLabel("plan 层指令转换: -");
  percep_label_ = new QLabel("perception nav: -");

  auto * nav2_box = new QGroupBox("nav2 本体");
  auto * nav2_lay = new QVBoxLayout(); nav2_lay->addWidget(nav2_label_); nav2_box->setLayout(nav2_lay);

  auto * plan_box = new QGroupBox("plan 层指令转换");
  auto * plan_lay = new QVBoxLayout(); plan_lay->addWidget(plan_label_); plan_box->setLayout(plan_lay);

  auto * percep_box = new QGroupBox("perception nav 相关（高级感知）");
  auto * percep_lay = new QVBoxLayout();
  percep_lay->addWidget(percep_label_);
  percep_box->setLayout(percep_lay);

  auto * root = new QVBoxLayout();
  root->addWidget(nav2_box);
  root->addWidget(plan_box);
  root->addWidget(percep_box);
  setLayout(root);

  // 订阅关键话题（新鲜度）

  amcl_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "amcl_pose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr) {
        amcl_status_.touch();
      });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr) {
        odom_status_.touch();
      });
  cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr) {
        cmd_vel_status_.touch();
      });

  // 2s 轮询节点在线 + 刷新文本
  timer_ = new QTimer(this);
  timer_->start(2000);
  connect(timer_, &QTimer::timeout, this, &NavStatusWidget::refresh);
  refresh();
}

void NavStatusWidget::refresh() {
  updateLabels();
}

QString NavStatusWidget::nodeLine(const std::string & name, const std::set<std::string> & online) {
  // get_node_names() 返回带前导斜杠的全限定名（如 /planner_server），硬编码名不带斜杠 → 补 "/"
  const bool up = online.count("/" + name) > 0;
  return QStringLiteral("%1 %2")
      .arg(up ? QStringLiteral("●") : QStringLiteral("○"))
      .arg(QString::fromStdString(name + (up ? "" : " (offline)")));
}

QString NavStatusWidget::dataText(const TopicStatus & s, double stale_thresh) {
  if (s.count == 0) return QStringLiteral("无数据");
  const double age = s.ageSeconds();
  if (age < stale_thresh) return QStringLiteral("活跃");
  return QStringLiteral("停滞 %1s").arg(age, 0, 'f', 1);
}

void NavStatusWidget::updateLabels() {
  std::set<std::string> online;
  for (const auto & n : node_->get_node_names()) online.insert(n);

  // nav2 本体（lifecycle 节点，在线即基本正常）
  nav2_label_->setText(
      nodeLine("planner_server", online) + "\n" +
      nodeLine("controller_server", online) + "\n" +
      nodeLine("bt_navigator", online) + "\n" +
      nodeLine("behavior_server", online));

  // plan 层指令转换（bridge 在线 + cmd_vel 是否有 nav2 输出）
  plan_label_->setText(
      nodeLine("cmd_vel_bridge", online) + "\n" +
      QStringLiteral("    cmd_vel 数据: %1").arg(dataText(cmd_vel_status_, 2.0)));

  // perception nav（在线 + 关键话题新鲜度）
  percep_label_->setText(
      nodeLine("map_server", online) + "\n" +
      nodeLine("amcl", online) + QStringLiteral("  /amcl_pose %1").arg(dataText(amcl_status_, 2.0)) + "\n" +
      nodeLine("ekf_filter_node", online) + QStringLiteral("  /odom %1").arg(dataText(odom_status_, 2.0)));

}

}  // namespace ylr1d_hmi