#include "ylr1d_hmi/panels/plan_panel.hpp"

#include <QDoubleValidator>
#include <cmath>

namespace ylr1d_hmi {

PlanPanel::PlanPanel(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(node)
{
  t0_ = std::chrono::steady_clock::now();
  // ── 输入区：目标 map 坐标 ──
  auto * grid = new QGridLayout();
  x_edit_ = new QLineEdit("0.0");
  y_edit_ = new QLineEdit("1.5");
  yaw_edit_ = new QLineEdit("0.0");
  for (auto * e : {x_edit_, y_edit_, yaw_edit_}) {
    e->setValidator(new QDoubleValidator(e));
    e->setFixedWidth(90);
  }
  grid->addWidget(new QLabel("目标 x (m):"), 0, 0);
  grid->addWidget(x_edit_, 0, 1);
  grid->addWidget(new QLabel("目标 y (m):"), 1, 0);
  grid->addWidget(y_edit_, 1, 1);
  grid->addWidget(new QLabel("目标 yaw (rad):"), 2, 0);
  grid->addWidget(yaw_edit_, 2, 1);

  send_btn_ = new QPushButton("发送导航");
  cancel_btn_ = new QPushButton("取消导航");
  connect(send_btn_, &QPushButton::clicked, this, &PlanPanel::onSendGoal);
  connect(cancel_btn_, &QPushButton::clicked, this, &PlanPanel::onCancelGoal);
  auto * btn_row = new QHBoxLayout();
  btn_row->addWidget(send_btn_);
  btn_row->addWidget(cancel_btn_);

  auto * input_box = new QGroupBox("决策层下发（NavigateToPose，map 系）");
  auto * input_lay = new QVBoxLayout();
  input_lay->addLayout(grid);
  input_lay->addLayout(btn_row);
  input_box->setLayout(input_lay);

  // ── 状态区 ──
  goal_state_label_ = new QLabel("goal: idle");
  pose_label_ = new QLabel("机器人 map 位姿: -");
  cmd_vel_label_ = new QLabel("nav2 cmd_vel: -");
  hint_label_ = new QLabel("提示：发送后观察 goal 状态与位姿变化；nav2 需 bringup_plan_nav 已起（含定位）。");
  goal_detail_label_ = new QLabel("指令: 未发送");
  // 运动可视化（nav2 cmd_vel → 底盘方向/旋转箭头）
  ch_dir_widget_ = new ChassisDirectionWidget(this);

  auto * state_box = new QGroupBox("导航状态");
  auto * state_lay = new QVBoxLayout();
  state_lay->addWidget(goal_state_label_);
  state_lay->addWidget(goal_detail_label_);
  state_lay->addWidget(pose_label_);
  state_lay->addWidget(cmd_vel_label_);
  state_lay->addWidget(ch_dir_widget_);
  state_lay->addWidget(hint_label_);
  state_box->setLayout(state_lay);

  // 指令下发记录（只显示，不落盘；让控制过程更清晰）
  cmd_log_ = new QPlainTextEdit();
  cmd_log_->setReadOnly(true);
  cmd_log_->setMaximumBlockCount(200);
  cmd_log_->setPlaceholderText("指令下发记录：发送导航目标 / 底盘执行指令会显示在这里");

  auto * root = new QVBoxLayout();
  root->addWidget(input_box);
  root->addWidget(state_box);
  root->addWidget(new QLabel("指令下发记录"));
  root->addWidget(cmd_log_);
  setLayout(root);

  // ── ROS：action client + 订阅 ──
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  amcl_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "amcl_pose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
        const auto & p = m->pose.pose;
        const double yaw = std::atan2(2.0 * (p.orientation.w * p.orientation.z +
                                             p.orientation.x * p.orientation.y),
                                      1.0 - 2.0 * (p.orientation.y * p.orientation.y +
                                                    p.orientation.z * p.orientation.z));
        amcl_pose_str_ = "(" + QString::number(p.position.x, 'f', 2).toStdString() +
                         ", " + QString::number(p.position.y, 'f', 2).toStdString() +
                         ", yaw " + QString::number(yaw, 'f', 2).toStdString() + ")";
        updateStatusText();
      });
  cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr m) {
        cmd_vel_str_ = "(vx " + QString::number(m->linear.x, 'f', 2).toStdString() +
                       ", vy " + QString::number(m->linear.y, 'f', 2).toStdString() +
                       ", wz " + QString::number(m->angular.z, 'f', 2).toStdString() + ")";
        // 运动可视化：Twist → mode/direction/speed（同 command_converter 三态映射）
        const double vx = m->linear.x, vy = m->linear.y, wz = m->angular.z;
        const double spd = std::hypot(vx, vy);
        int mode; double dir; double speed;
        if (spd <= 0.02 && std::abs(wz) <= 0.02) { mode = 2; dir = 0.0; speed = 0.0; }
        else if (std::abs(wz) > 0.02 && (spd <= 0.02 || std::abs(wz) > 0.15)) { mode = 1; dir = 0.0; speed = wz; }
        else { mode = 0; dir = std::atan2(vy, vx); speed = spd; }
        if (ch_dir_widget_) ch_dir_widget_->setParams(mode, dir, speed);
        if (mode != last_mode_) {
          last_mode_ = mode;
          const char * ms = mode == 0 ? "平移" : (mode == 1 ? "旋转" : "暂停");
          appendLog(QString("底盘指令: %1 (dir %2, speed %3)")
              .arg(ms).arg(dir, 0, 'f', 2).arg(speed, 0, 'f', 2).toStdString());
        }
        updateStatusText();
      });

  // 20ms 定时刷新（spin_some 由 main 的 QTimer 驱动；此处刷新状态文本）
  auto * timer = new QTimer(this);
  timer->start(200);
  connect(timer, &QTimer::timeout, this, &PlanPanel::refresh);
}

void PlanPanel::onSendGoal() {
  const double x = x_edit_->text().toDouble();
  const double y = y_edit_->text().toDouble();
  const double yaw = yaw_edit_->text().toDouble();

  if (!nav_client_->wait_for_action_server(std::chrono::seconds(2))) {
    goal_state_str_ = "FAIL: navigate_to_pose 服务不可用（bringup_plan_nav 未起？）";
    updateStatusText();
    return;
  }

  auto goal = NavigateToPose::Goal();
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = x;
  goal.pose.pose.position.y = y;
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

  auto send_opt = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opt.goal_response_callback =
      [this](const GoalHandle::SharedPtr & gh) {
        if (gh) {
          active_goal_ = gh;
          goal_state_str_ = "accepted";
        } else {
          goal_state_str_ = "rejected";
        }
        updateStatusText();
      };
  send_opt.feedback_callback =
      [this](GoalHandle::SharedPtr,
             const std::shared_ptr<const NavigateToPose::Feedback>) {
        goal_state_str_ = "executing";
        updateStatusText();
      };
  send_opt.result_callback =
      [this](const GoalHandle::WrappedResult & res) {
        active_goal_.reset();
        goal_active_ = false;
        switch (res.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            goal_state_str_ = "succeeded";
            break;
          case rclcpp_action::ResultCode::ABORTED:
            goal_state_str_ = "aborted";
            break;
          default:
            goal_state_str_ = "canceled/failed";
            break;
        }
        appendLog("导航结束: " + goal_state_str_);
        updateStatusText();
      };

  goal_start_ = std::chrono::steady_clock::now();
  goal_x_ = x; goal_y_ = y; goal_yaw_ = yaw;
  goal_active_ = true;
  appendLog(QString("下发导航目标 (%1, %2, yaw %3)")
      .arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(yaw, 0, 'f', 2).toStdString());
  nav_client_->async_send_goal(goal, send_opt);
  goal_state_str_ = "sending...";
  updateStatusText();
}

void PlanPanel::onCancelGoal() {
  if (!active_goal_) {
    goal_state_str_ = "cancel: 无活动 goal";
    updateStatusText();
    return;
  }
  const auto gh = active_goal_;
  active_goal_.reset();
  nav_client_->async_cancel_goal(gh);   // Humble 无 cancel options；结果经 result_callback 更新
  goal_state_str_ = "canceling...";
  updateStatusText();
}

void PlanPanel::refresh() {
  updateStatusText();
}

void PlanPanel::appendLog(const std::string & msg) {
  const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t0_).count();
  cmd_log_->appendPlainText(QString("[%1s] %2")
      .arg(t, 0, 'f', 1).arg(QString::fromStdString(msg)));
}

void PlanPanel::updateStatusText() {
  goal_state_label_->setText(QString::fromStdString("goal: " + goal_state_str_));
  // 控制指令详情 + 执行时长（控制过程可观）
  QString detail = QStringLiteral("指令: 目标 (%1, %2, yaw %3)")
      .arg(goal_x_, 0, 'f', 2).arg(goal_y_, 0, 'f', 2).arg(goal_yaw_, 0, 'f', 2);
  if (goal_active_) {
    const double dt = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - goal_start_).count();
    detail += QStringLiteral(" · 执行中 %1s").arg(dt, 0, 'f', 1);
  } else if (goal_state_str_ != "idle") {
    detail += QStringLiteral(" · 结果 %1").arg(QString::fromStdString(goal_state_str_));
  } else {
    detail += QStringLiteral(" · 未发送");
  }
  goal_detail_label_->setText(detail);
  pose_label_->setText(QString::fromStdString("机器人 map 位姿: " + amcl_pose_str_));
  cmd_vel_label_->setText(QString::fromStdString("nav2 cmd_vel: " + cmd_vel_str_));
}

}  // namespace ylr1d_hmi