// 机械臂规划系统状态 Widget 实现（MoveitStatusWidget）：节点在线 + 规划接口话题新鲜度。
#include "ylr1d_hmi/panels/moveit_status_widget.hpp"

#include <QGroupBox>
#include <QVBoxLayout>

namespace ylr1d_hmi {

MoveitStatusWidget::MoveitStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(std::move(node))
{
  move_group_label_ = new QLabel("move_group 本体: -");
  bridge_label_ = new QLabel("plan 层指令转换: -");
  topic_label_ = new QLabel("规划接口: -");

  auto * move_group_box = new QGroupBox("move_group 本体");
  auto * move_group_lay = new QVBoxLayout();
  move_group_lay->addWidget(move_group_label_);
  move_group_box->setLayout(move_group_lay);

  auto * bridge_box = new QGroupBox("plan 层指令转换（moveit_bridge）");
  auto * bridge_lay = new QVBoxLayout();
  bridge_lay->addWidget(bridge_label_);
  bridge_box->setLayout(bridge_lay);

  auto * topic_box = new QGroupBox("规划接口话题（/plan/moveit/*）");
  auto * topic_lay = new QVBoxLayout();
  topic_lay->addWidget(topic_label_);
  topic_box->setLayout(topic_lay);

  auto * root = new QVBoxLayout();
  root->addWidget(move_group_box);
  root->addWidget(bridge_box);
  root->addWidget(topic_box);
  setLayout(root);

  // 订阅规划接口话题（新鲜度）：P4 新接口（带 part）
  moveit_goal_sub_ = node_->create_subscription<ylr1d_plan_moveit::msg::MoveItGoal>(
      "plan/moveit/moveit_goal", 10,
      [this](const ylr1d_plan_moveit::msg::MoveItGoal::SharedPtr) {
        moveit_goal_status_.touch();
      });
  gripper_goal_sub_ = node_->create_subscription<ylr1d_plan_moveit::msg::GripperGoal>(
      "plan/moveit/gripper_goal", 10,
      [this](const ylr1d_plan_moveit::msg::GripperGoal::SharedPtr) {
        gripper_goal_status_.touch();
      });

  // 2s 轮询节点在线 + 刷新文本
  timer_ = new QTimer(this);
  timer_->start(2000);
  connect(timer_, &QTimer::timeout, this, &MoveitStatusWidget::refresh);
  refresh();
}

void MoveitStatusWidget::refresh() {
  updateLabels();
}

QString MoveitStatusWidget::nodeLine(const std::string & name, const std::set<std::string> & online) {
  // get_node_names() 返回带前导斜杠的全限定名（如 /move_group），硬编码名不带斜杠 → 补 "/"
  const bool up = online.count("/" + name) > 0;
  return QStringLiteral("%1 %2")
      .arg(up ? QStringLiteral("●") : QStringLiteral("○"))
      .arg(QString::fromStdString(name + (up ? "" : " (offline)")));
}

QString MoveitStatusWidget::dataText(const TopicStatus & s, double stale_thresh) {
  if (s.count == 0) return QStringLiteral("无数据");
  const double age = s.ageSeconds();
  if (age < stale_thresh) return QStringLiteral("活跃");
  return QStringLiteral("停滞 %1s").arg(age, 0, 'f', 1);
}

void MoveitStatusWidget::updateLabels() {
  std::set<std::string> online;
  for (const auto & n : node_->get_node_names()) online.insert(n);

  // move_group 本体（MoveIt 逆解 + 运动规划服务端）
  move_group_label_->setText(
      nodeLine("move_group", online) + QStringLiteral("    /compute_ik + /plan_kinematic_path"));

  // plan 层指令转换（moveit_bridge 在线：规划 → 转译层 ArmMove/GripperMove）
  bridge_label_->setText(
      nodeLine("moveit_bridge", online) + QStringLiteral("    规划 → 转译层执行"));

  // 规划接口话题新鲜度（目标话题是事件驱动：只在决策层发指令时更新）
  topic_label_->setText(
      QStringLiteral("/plan/moveit/moveit_goal: %1").arg(dataText(moveit_goal_status_, 5.0)) + "\n" +
      QStringLiteral("/plan/moveit/gripper_goal: %1").arg(dataText(gripper_goal_status_, 5.0)));
}

}  // namespace ylr1d_hmi