#include "ylr1d_hmi/panels/decision_panel.hpp"

#include <QDoubleValidator>
#include <QStandardItemModel>

#include <cmath>
#include <vector>

namespace ylr1d_hmi {

namespace {
// 任务参数模板（顺序 = Mission args 约定）：
//   底座 base_move:  [dx, dy, dtheta]
//   机械臂 arm_move: [part, dx, dy, dz, droll, dpitch, dyaw]
const char * kBaseLabels[] = {"dx (m)", "dy (m)", "dtheta (rad)"};
const char * kBaseDefs[] = {"0.5", "0.0", "0.0"};
const char * kArmLabels[] = {"part (1=左 2=右)", "dx (m)", "dy (m)", "dz (m)",
                             "droll (rad)", "dpitch (rad)", "dyaw (rad)"};
const char * kArmDefs[] = {"1", "0.05", "0.0", "0.1", "0.0", "0.0", "0.0"};
// 躯干瞄准 torso_aim：直接输入瞄准点（map 系，决策层 TF 转 Link_Base 后送 plan 层解算）
const char * kTorsoLabels[] = {"瞄准点 x (m, map 系)", "瞄准点 y (m)", "瞄准点 z (m)"};
const char * kTorsoDefs[] = {"0.5", "0.0", "0.8"};  // 默认可达点（相机前方 ~0.5m、相机高度）
}  // namespace

DecisionPanel::DecisionPanel(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(node)
{
  t0_ = std::chrono::steady_clock::now();

  // ── 任务选择 ──
  task_combo_ = new QComboBox();
  task_combo_->addItem("底座相对移动 (base_move)");
  task_combo_->addItem("机械臂末端相对移动 (arm_move)");
  task_combo_->addItem("躯干瞄准 (torso_aim)");
  connect(task_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &DecisionPanel::onTaskChanged);

  // ── 参数表单（7 行，按任务显示/隐藏）──
  auto * grid = new QGridLayout();
  for (int i = 0; i < 7; ++i) {
    param_labels_[i] = new QLabel("");
    param_edits_[i] = new QLineEdit();
    param_edits_[i]->setValidator(new QDoubleValidator(param_edits_[i]));
    param_edits_[i]->setFixedWidth(100);
    grid->addWidget(param_labels_[i], i, 0);
    grid->addWidget(param_edits_[i], i, 1);
  }

  send_btn_ = new QPushButton("发送任务");
  cancel_btn_ = new QPushButton("取消任务");
  connect(send_btn_, &QPushButton::clicked, this, &DecisionPanel::onSend);
  connect(cancel_btn_, &QPushButton::clicked, this, &DecisionPanel::onCancel);
  auto * btn_row = new QHBoxLayout();
  btn_row->addWidget(send_btn_);
  btn_row->addWidget(cancel_btn_);

  auto * input_box = new QGroupBox("任务下发（Mission action）");
  auto * input_lay = new QVBoxLayout();
  input_lay->addWidget(task_combo_);
  input_lay->addLayout(grid);
  input_lay->addLayout(btn_row);
  input_box->setLayout(input_lay);

  // ── 状态区 ──
  state_label_ = new QLabel("任务: idle");
  health_label_ = new QLabel("决策层健康: -");
  auto * hint = new QLabel("提示：底座/机械臂 = 相对当前位姿增量；躯干 = 瞄准点（map 系，需在相机可达锥内：机器人前方 ~0.5m、z≈0.8m 相机高度附近，超出报'目标不可达'）。需 bringup_decision（物理+感知+定位+nav2+moveit+决策层）已起。");
  auto * state_box = new QGroupBox("任务状态");
  auto * state_lay = new QVBoxLayout();
  state_lay->addWidget(state_label_);
  state_lay->addWidget(health_label_);
  state_lay->addWidget(hint);
  state_box->setLayout(state_lay);

  // 指令下发记录（只显示，不落盘）
  cmd_log_ = new QPlainTextEdit();
  cmd_log_->setReadOnly(true);
  cmd_log_->setMaximumBlockCount(200);
  cmd_log_->setPlaceholderText("指令下发记录：任务 / 阶段 / 结果 会显示在这里");

  auto * root = new QVBoxLayout();
  root->addWidget(input_box);
  root->addWidget(state_box);
  root->addWidget(new QLabel("指令下发记录"));
  root->addWidget(cmd_log_);
  setLayout(root);

  // ── ROS ──
  mission_client_ = rclcpp_action::create_client<Mission>(node_, "decision/mission");
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "decision/status", 10,
      [this](const std_msgs::msg::String::SharedPtr m) {
        last_phase_ = m->data;
        updateStatusText();
      });
  health_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "decision/health", 10,
      [this](const std_msgs::msg::String::SharedPtr m) {
        health_str_ = m->data;
        updateStatusText();
      });

  onTaskChanged(0);
  auto * timer = new QTimer(this);
  timer->start(200);
  connect(timer, &QTimer::timeout, this, &DecisionPanel::refresh);
}

void DecisionPanel::onTaskChanged(int index) {
  // 任务参数模板表：0=base_move(3) 1=arm_move(7) 2=torso_aim(3)
  static const int kCounts[] = {3, 7, 3};
  static const char ** kLabels[] = {kBaseLabels, kArmLabels, kTorsoLabels};
  static const char ** kDefs[] = {kBaseDefs, kArmDefs, kTorsoDefs};
  param_count_ = kCounts[index];
  const char ** labels = kLabels[index];
  const char ** defs = kDefs[index];
  for (int i = 0; i < 7; ++i) {
    const bool visible = (i < param_count_);
    param_labels_[i]->setVisible(visible);
    param_edits_[i]->setVisible(visible);
    if (visible) {
      param_labels_[i]->setText(labels[i]);
      param_edits_[i]->setText(defs[i]);
    }
  }
  updateStatusText();
}

void DecisionPanel::onSend() {
  static const char * kTaskNames[] = {"base_move", "arm_move", "torso_aim"};
  const std::string task = kTaskNames[task_combo_->currentIndex()];

  if (!mission_client_->wait_for_action_server(std::chrono::seconds(2))) {
    goal_state_str_ = "FAIL: /decision/mission 不可用（bringup_decision 未起？）";
    updateStatusText();
    return;
  }

  auto goal = Mission::Goal();
  goal.task = task;
  for (int i = 0; i < param_count_; ++i) {
    goal.args.push_back(param_edits_[i]->text().toDouble());
  }

  auto send_opt = rclcpp_action::Client<Mission>::SendGoalOptions();
  send_opt.goal_response_callback =
      [this](const GoalHandle::SharedPtr & gh) {
        if (gh) {
          active_goal_ = gh;
          goal_state_str_ = "accepted";
        } else {
          goal_state_str_ = "rejected（中层忙碌?）";
        }
        updateStatusText();
      };
  send_opt.feedback_callback =
      [this](GoalHandle::SharedPtr, const std::shared_ptr<const Mission::Feedback> fb) {
        goal_state_str_ = "executing";
        if (fb) {
          last_phase_ = fb->phase;
          const float p = fb->progress;
          if (p >= 0.0f) {
            goal_state_str_ += " · " + std::to_string(static_cast<int>(p * 100.0f)) + "%";
          }
        }
        updateStatusText();
      };
  send_opt.result_callback =
      [this](const GoalHandle::WrappedResult & res) {
        active_goal_.reset();
        goal_active_ = false;
        std::string out;
        switch (res.code) {
          case rclcpp_action::ResultCode::SUCCEEDED: out = "succeeded"; break;
          case rclcpp_action::ResultCode::ABORTED:   out = "aborted"; break;
          default:                                   out = "canceled/failed"; break;
        }
        const std::string msg = res.result ? res.result->message : "";
        goal_state_str_ = out + " (" + msg + ")";
        appendLog("任务结束: " + goal_state_str_);
        updateStatusText();
      };

  goal_start_ = std::chrono::steady_clock::now();
  goal_active_ = true;
  last_task_ = task;
  std::string argstr;
  for (const double a : goal.args) argstr += " " + std::to_string(a);
  appendLog("下发任务 " + task + " 参数:[" + argstr + " ]");
  mission_client_->async_send_goal(goal, send_opt);
  goal_state_str_ = "sending...";
  updateStatusText();
}

void DecisionPanel::onCancel() {
  if (!active_goal_) {
    goal_state_str_ = "cancel: 无活动任务";
    updateStatusText();
    return;
  }
  const auto gh = active_goal_;
  active_goal_.reset();
  mission_client_->async_cancel_goal(gh);
  goal_state_str_ = "canceling...";
  updateStatusText();
}

void DecisionPanel::refresh() {
  updateStatusText();
}

void DecisionPanel::appendLog(const std::string & msg) {
  const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t0_).count();
  cmd_log_->appendPlainText(QStringLiteral("[%1s] %2")
      .arg(t, 0, 'f', 1).arg(QString::fromStdString(msg)));
}

void DecisionPanel::updateStatusText() {
  QString s = QStringLiteral("任务: %1 · %2")
      .arg(QString::fromStdString(last_task_))
      .arg(QString::fromStdString(goal_state_str_));
  if (goal_active_) {
    const double dt = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - goal_start_).count();
    s += QStringLiteral(" · 执行中 %1s").arg(dt, 0, 'f', 1);
  }
  if (!last_phase_.empty() && last_phase_ != "-") {
    s += QStringLiteral(" · 阶段 %1").arg(QString::fromStdString(last_phase_));
  }
  state_label_->setText(s);
  health_label_->setText(QStringLiteral("决策层健康: %1")
      .arg(QString::fromStdString(health_str_)));
}

}  // namespace ylr1d_hmi