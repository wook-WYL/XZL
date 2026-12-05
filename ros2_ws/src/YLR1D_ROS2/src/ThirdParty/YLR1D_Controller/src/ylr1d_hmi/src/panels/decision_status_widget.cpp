// 决策层系统状态 Widget 实现（DecisionStatusWidget）：节点在线 + 任务/健康话题新鲜度。
#include "ylr1d_hmi/panels/decision_status_widget.hpp"

#include <QGroupBox>
#include <QVBoxLayout>

#include <utility>

namespace ylr1d_hmi {

DecisionStatusWidget::DecisionStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(std::move(node))
{
  nodes_label_ = new QLabel("决策层节点: -");
  task_label_ = new QLabel("任务: -");
  health_label_ = new QLabel("决策层健康: -");

  auto * nodes_box = new QGroupBox("决策层节点（顶层/中层/下层）");
  auto * nodes_lay = new QVBoxLayout();
  nodes_lay->addWidget(nodes_label_);
  nodes_box->setLayout(nodes_lay);

  auto * task_box = new QGroupBox("任务状态");
  auto * task_lay = new QVBoxLayout();
  task_lay->addWidget(task_label_);
  task_box->setLayout(task_lay);

  auto * health_box = new QGroupBox("决策层健康（/decision/health）");
  auto * health_lay = new QVBoxLayout();
  health_lay->addWidget(health_label_);
  health_box->setLayout(health_lay);

  auto * root = new QVBoxLayout();
  root->addWidget(nodes_box);
  root->addWidget(task_box);
  root->addWidget(health_box);
  setLayout(root);

  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "decision/status", 10,
      [this](const std_msgs::msg::String::SharedPtr m) {
        status_topic_.touch();
        last_status_ = m->data;
      });
  health_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "decision/health", 10,
      [this](const std_msgs::msg::String::SharedPtr) { health_topic_.touch(); });

  timer_ = new QTimer(this);
  timer_->start(2000);
  connect(timer_, &QTimer::timeout, this, &DecisionStatusWidget::refresh);
  refresh();
}

void DecisionStatusWidget::refresh() {
  updateLabels();
}

QString DecisionStatusWidget::nodeLine(const std::string & name,
                                       const std::set<std::string> & online) {
  // get_node_names() 返回带前导斜杠的全限定名（如 /mission_server）
  const bool up = online.count("/" + name) > 0;
  return QStringLiteral("%1 %2")
      .arg(up ? QStringLiteral("●") : QStringLiteral("○"))
      .arg(QString::fromStdString(name + (up ? "" : " (offline)")));
}

QString DecisionStatusWidget::dataText(const TopicStatus & s, double stale_thresh) {
  if (s.count == 0) return QStringLiteral("无数据");
  const double age = s.ageSeconds();
  if (age < stale_thresh) return QStringLiteral("活跃");
  return QStringLiteral("停滞 %1s").arg(age, 0, 'f', 1);
}

void DecisionStatusWidget::updateLabels() {
  std::set<std::string> online;
  for (const auto & n : node_->get_node_names()) online.insert(n);

  nodes_label_->setText(
      nodeLine("mission_server", online) + QStringLiteral("   ") +
      nodeLine("decision", online) + QStringLiteral("   ") +
      nodeLine("plan_client", online));

  task_label_->setText(
      QStringLiteral("/decision/status: %1\n最近事件: %2")
          .arg(dataText(status_topic_, 5.0))
          .arg(QString::fromStdString(last_status_)));

  health_label_->setText(
      QStringLiteral("/decision/health: %1")
          .arg(dataText(health_topic_, 5.0)));
}

}  // namespace ylr1d_hmi