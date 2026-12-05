#include "ylr1d_hmi/panels/moveit_panel.hpp"

#include <QDoubleValidator>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QString>

#include <tf2/time.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace ylr1d_hmi {

namespace {
constexpr int8_t kGripperNoop = -1;
constexpr int8_t kGripperOpen = 0;
constexpr int8_t kGripperClose = 1;
}  // namespace

MoveitPanel::MoveitPanel(rclcpp::Node::SharedPtr node, QWidget * parent)
  : QWidget(parent), node_(node)
{
  t0_ = std::chrono::steady_clock::now();

  // ── 1. 组合目标（part + 位姿 + 夹爪模式 + 仅夹爪）──────────
  arm_part_combo_ = new QComboBox();
  arm_part_combo_->addItem("0 躯干（瞄准点）", 0);
  arm_part_combo_->addItem("1 左臂", 1);
  arm_part_combo_->addItem("2 右臂", 2);
  x_edit_ = new QLineEdit("0.15");
  y_edit_ = new QLineEdit("0.45");
  z_edit_ = new QLineEdit("0.65");
  qx_edit_ = new QLineEdit("0.0");
  qy_edit_ = new QLineEdit("0.0");
  qz_edit_ = new QLineEdit("0.0");
  qw_edit_ = new QLineEdit("1.0");
  for (auto * e : {x_edit_, y_edit_, z_edit_, qx_edit_, qy_edit_, qz_edit_, qw_edit_}) {
    e->setValidator(new QDoubleValidator(e));
    e->setFixedWidth(70);
  }
  gripper_mode_combo_ = new QComboBox();
  gripper_mode_combo_->addItem("-1 不动夹爪", kGripperNoop);
  gripper_mode_combo_->addItem("0 张开", kGripperOpen);
  gripper_mode_combo_->addItem("1 闭合", kGripperClose);
  only_gripper_check_ = new QCheckBox("仅夹爪（不发臂段）");
  send_btn_ = new QPushButton("发送目标");
  cancel_btn_ = new QPushButton("取消目标");
  cancel_btn_->setEnabled(false);
  connect(send_btn_, &QPushButton::clicked, this, &MoveitPanel::onSendGoal);
  connect(cancel_btn_, &QPushButton::clicked, this, &MoveitPanel::onCancel);
  // 切换 part → 输入框填充该 part 当前末端位姿（TF），便于微调
  connect(arm_part_combo_, qOverload<int>(&QComboBox::currentIndexChanged),
          this, &MoveitPanel::onPartChanged);

  auto * pose_grid = new QGridLayout();
  pose_grid->addWidget(new QLabel("part:"), 0, 0);
  pose_grid->addWidget(arm_part_combo_, 0, 1);
  pose_grid->addWidget(new QLabel("x (m):"), 1, 0);
  pose_grid->addWidget(x_edit_, 1, 1);
  pose_grid->addWidget(new QLabel("y (m):"), 2, 0);
  pose_grid->addWidget(y_edit_, 2, 1);
  pose_grid->addWidget(new QLabel("z (m):"), 3, 0);
  pose_grid->addWidget(z_edit_, 3, 1);
  pose_grid->addWidget(new QLabel("qx:"), 4, 0);
  pose_grid->addWidget(qx_edit_, 4, 1);
  pose_grid->addWidget(new QLabel("qy:"), 5, 0);
  pose_grid->addWidget(qy_edit_, 5, 1);
  pose_grid->addWidget(new QLabel("qz:"), 6, 0);
  pose_grid->addWidget(qz_edit_, 6, 1);
  pose_grid->addWidget(new QLabel("qw:"), 7, 0);
  pose_grid->addWidget(qw_edit_, 7, 1);
  pose_grid->addWidget(new QLabel("夹爪:"), 8, 0);
  pose_grid->addWidget(gripper_mode_combo_, 8, 1);
  pose_grid->addWidget(only_gripper_check_, 9, 0, 1, 2);
  pose_grid->addWidget(send_btn_, 10, 0);
  pose_grid->addWidget(cancel_btn_, 10, 1);

  auto * pose_box = new QGroupBox(
      "组合目标（/plan/moveit/moveit_move action；位姿统一 Link_Base 机器人基座系；"
      "躯干时 x/y/z=瞄准点、q 忽略由解算器生成）");
  auto * pose_lay = new QVBoxLayout();
  pose_lay->addLayout(pose_grid);
  pose_box->setLayout(pose_lay);


  // ── 2. 执行状态 + 当前位姿 + 目标结果 + 指令记录 ────────────
  exec_state_label_ = new QLabel("执行状态: 未发送");
  cur_pose_label_ = new QLabel("当前末端位姿: 暂无（等待 TF）");
  result_label_ = new QLabel("目标结果: 暂无");
  auto * hint = new QLabel(
      "提示：需 bringup_plan_moveit 已起（move_group + moveit_bridge + moveit_goal_server + 转译层）。");
  cmd_log_ = new QPlainTextEdit();
  cmd_log_->setReadOnly(true);
  cmd_log_->setMaximumBlockCount(200);
  cmd_log_->setPlaceholderText("指令下发记录：组合目标 / 取消会显示在这里");

  auto * status_box = new QGroupBox("执行状态 / 当前位姿 / 目标结果");
  auto * status_lay = new QVBoxLayout();
  status_lay->addWidget(exec_state_label_);
  status_lay->addWidget(cur_pose_label_);
  status_lay->addWidget(result_label_);
  status_lay->addWidget(hint);
  status_box->setLayout(status_lay);

  auto * root = new QVBoxLayout();
  root->addWidget(pose_box);
  root->addWidget(status_box);
  root->addWidget(new QLabel("指令下发记录"));
  root->addWidget(cmd_log_);
  setLayout(root);

  // ── ROS：action 客户端 ──
  action_client_ = rclcpp_action::create_client<MoveItMove>(node_, "plan/moveit/moveit_move");

  // ── TF（当前末端位姿查询）──
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);

  // 200ms 定时刷新状态文本（spin_some 由 main 的 QTimer 驱动）
  auto * timer = new QTimer(this);
  timer->start(200);
  connect(timer, &QTimer::timeout, this, &MoveitPanel::refresh);

  // 构造后主动填充当前 part（默认 0 躯干）的末端位姿，避免默认值不可达
  onPartChanged();
}

// ── part / 位姿构建 ────────────────────────────────────────────
int8_t MoveitPanel::currentPart() const {
  return static_cast<int8_t>(arm_part_combo_->currentData().toInt());
}

geometry_msgs::msg::PoseStamped MoveitPanel::currentPose() const {
  geometry_msgs::msg::PoseStamped pose;
  // 统一 Link_Base 系（机器人基座系）：躯干末端 Link_GlobalCameraSensor / 臂末端
  // Link_LeftArm7、Link_RightArm7 都相对基座
  pose.header.frame_id = "Link_Base";
  // stamp 留 0（TimePointZero）：未开 sim 时钟时墙钟戳与 TF(sim) 不匹配会
  // extrapolation——moveit 手动 TF 转换用 TimePointZero（moveit README 实跑踩坑 9）
  pose.pose.position.x = x_edit_->text().toDouble();
  pose.pose.position.y = y_edit_->text().toDouble();
  pose.pose.position.z = z_edit_->text().toDouble();
  pose.pose.orientation.x = qx_edit_->text().toDouble();
  pose.pose.orientation.y = qy_edit_->text().toDouble();
  pose.pose.orientation.z = qz_edit_->text().toDouble();
  pose.pose.orientation.w = qw_edit_->text().toDouble();
  return pose;
}

// ── 发送 / 取消 ────────────────────────────────────────────────
void MoveitPanel::sendGoal(const std::shared_ptr<MoveItMove::Goal> & goal) {
  if (!action_client_->wait_for_action_server(std::chrono::seconds(1))) {
    setStatus("执行状态: action 服务器不可用（moveit_goal_server 未起？）");
    setResult("目标结果: 发送失败（服务器不可用）");
    return;
  }
  auto send_opt = rclcpp_action::Client<MoveItMove>::SendGoalOptions();
  send_opt.goal_response_callback =
      [this](const GoalHandle::SharedPtr & gh) { onGoalResponse(gh); };
  send_opt.feedback_callback =
      [this](const GoalHandle::SharedPtr & gh,
             const std::shared_ptr<const MoveItMove::Feedback> & fb) { onFeedback(gh, fb); };
  send_opt.result_callback =
      [this](const GoalHandle::WrappedResult & res) { onResult(res); };
  action_client_->async_send_goal(*goal, send_opt);   // async_send_goal 收 const Goal&
}

void MoveitPanel::onSendGoal() {
  const int8_t part = currentPart();
  const bool only_gripper = only_gripper_check_->isChecked();
  const int8_t gm = static_cast<int8_t>(gripper_mode_combo_->currentData().toInt());

  // 本地校验提示（服务器仍会 REJECT，这里先给出明确提示）
  if (only_gripper && part == 0) {
    appendLog("提示: 躯干无夹爪，仅夹爪会被忽略（无动作）");
  }
  if (only_gripper && gm < kGripperNoop) {
    appendLog("提示: 仅夹爪但夹爪模式=不动，服务器将拒绝（无动作可执行）");
  }

  auto goal = std::make_shared<MoveItMove::Goal>();
  goal->part = part;
  if (!only_gripper) {
    goal->pose = currentPose();   // 躯干：position=瞄准点（orientation 被服务器忽略）
  }
  goal->gripper_mode = gm;

  const std::string s = QString("moveit_move: part=%1 %2 夹爪=%3 [%4]")
      .arg(static_cast<int>(part))
      .arg(only_gripper ? QString("仅夹爪") :
           QString("位姿 (%1, %2, %3)")
               .arg(goal->pose.pose.position.x, 0, 'f', 3)
               .arg(goal->pose.pose.position.y, 0, 'f', 3)
               .arg(goal->pose.pose.position.z, 0, 'f', 3))
      .arg(gm)
      .arg(QString::fromStdString(goal->pose.header.frame_id))
      .toStdString();
  appendLog(s);
  // 清掉上一次结果（避免历史残留被误认为本次结果）；本次结果由 onResult 回填
  setStatus("执行状态: 已发送 part=" + std::to_string(static_cast<int>(part)) + "（等待接受）");
  setResult("目标结果: 已发送，等待结果…");
  cancel_btn_->setEnabled(false);   // 收到 ACCEPTED 后启用
  sendGoal(goal);
}

void MoveitPanel::onCancel() {
  if (!active_goal_) return;
  appendLog("取消目标…");
  setStatus("执行状态: 取消中…");
  action_client_->async_cancel_goal(active_goal_);
  // 结果由 onResult（CANCELED）收尾
}

// ── action 回调 ────────────────────────────────────────────────
void MoveitPanel::onGoalResponse(const GoalHandle::SharedPtr & gh) {
  if (!gh) {
    setStatus("执行状态: 目标被拒绝（忙碌或参数无效）");
    setResult("目标结果: 被拒绝");
    cancel_btn_->setEnabled(false);
    return;
  }
  active_goal_ = gh;
  cancel_btn_->setEnabled(true);
  setStatus("执行状态: 已接受（ACCEPTED），执行中…");
}

void MoveitPanel::onFeedback(const GoalHandle::SharedPtr &,
                             const std::shared_ptr<const MoveItMove::Feedback> & fb) {
  if (fb && !fb->phase.empty()) {
    setStatus("执行状态: " + fb->phase);
  }
}

void MoveitPanel::onResult(const GoalHandle::WrappedResult & res) {
  active_goal_.reset();
  cancel_btn_->setEnabled(false);
  const std::string msg = res.result ? res.result->message : std::string("no message");
  switch (res.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      setStatus("执行状态: 已完成（" + msg + "）");
      setResult("目标结果: 成功（" + msg + "）");
      appendLog("目标成功: " + msg);
      break;
    case rclcpp_action::ResultCode::ABORTED:
      setStatus("执行状态: 失败（" + msg + "）");
      setResult("目标结果: 失败（" + msg + "）");
      appendLog("目标失败: " + msg);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      setStatus("执行状态: 已取消（" + msg + "）");
      setResult("目标结果: 已取消（" + msg + "）");
      appendLog("目标已取消: " + msg);
      break;
    default:
      setStatus("执行状态: 未知结果");
      setResult("目标结果: 未知（" + msg + "）");
      break;
  }
}

// ── 状态显示 ───────────────────────────────────────────────────
void MoveitPanel::setStatus(const std::string & text) {
  exec_state_label_->setText(QString::fromStdString(text));
}

void MoveitPanel::setResult(const std::string & text) {
  result_label_->setText(QString::fromStdString(text));
}

void MoveitPanel::onPartChanged() {
  // part=0（躯干瞄准）时姿态输入无意义（解算器生成）→ 置灰；其余 part 正常编辑
  const bool torso = (currentPart() == 0);
  for (auto * e : {qx_edit_, qy_edit_, qz_edit_, qw_edit_}) e->setEnabled(!torso);

  // 切换 part → 输入框填充该 part 当前末端位姿（TF），便于微调
  geometry_msgs::msg::PoseStamped p;
  if (!queryCurrentPose(currentPart(), p)) return;
  if (torso) {
    // 躯干：x/y/z = 瞄准目标点。默认填"相机前方 0.5m"（光轴 +X 前方），
    // 而不是相机自身位置——瞄准点=相机原点时目标退化（t≈0）必失败（2026-08-20 实测）。
    const double x = p.pose.orientation.x, y = p.pose.orientation.y,
                 z = p.pose.orientation.z, w = p.pose.orientation.w;
    // 四元数旋转 (1,0,0)：v' = (1-2(y²+z²), 2(wz+xy), 2(xz-wy))
    const double fx = 1.0 - 2.0 * (y * y + z * z);
    const double fy = 2.0 * (w * z + x * y);
    const double fz = 2.0 * (x * z - w * y);
    constexpr double kDefaultAimDist = 0.5;
    x_edit_->setText(QString::number(p.pose.position.x + kDefaultAimDist * fx, 'f', 3));
    y_edit_->setText(QString::number(p.pose.position.y + kDefaultAimDist * fy, 'f', 3));
    z_edit_->setText(QString::number(p.pose.position.z + kDefaultAimDist * fz, 'f', 3));
  } else {
    x_edit_->setText(QString::number(p.pose.position.x, 'f', 3));
    y_edit_->setText(QString::number(p.pose.position.y, 'f', 3));
    z_edit_->setText(QString::number(p.pose.position.z, 'f', 3));
    qx_edit_->setText(QString::number(p.pose.orientation.x, 'f', 3));
    qy_edit_->setText(QString::number(p.pose.orientation.y, 'f', 3));
    qz_edit_->setText(QString::number(p.pose.orientation.z, 'f', 3));
    qw_edit_->setText(QString::number(p.pose.orientation.w, 'f', 3));
  }
}

void MoveitPanel::refresh() {
  // 实时查询当前末端位姿（TF）：统一 Link_Base 系
  geometry_msgs::msg::PoseStamped p;
  if (queryCurrentPose(currentPart(), p)) {
    cur_pose_label_->setText(QString(
        "当前末端位姿 [Link_Base]: (%1, %2, %3) q(%4, %5, %6, %7)")
        .arg(p.pose.position.x, 0, 'f', 3)
        .arg(p.pose.position.y, 0, 'f', 3)
        .arg(p.pose.position.z, 0, 'f', 3)
        .arg(p.pose.orientation.x, 0, 'f', 3)
        .arg(p.pose.orientation.y, 0, 'f', 3)
        .arg(p.pose.orientation.z, 0, 'f', 3)
        .arg(p.pose.orientation.w, 0, 'f', 3));
  } else {
    cur_pose_label_->setText("当前末端位姿: 无 TF");
  }
}

bool MoveitPanel::queryCurrentPose(int8_t part, geometry_msgs::msg::PoseStamped & out) const {
  const char * child = nullptr;
  switch (part) {
    case 0: child = "Link_GlobalCameraSensor";  break;  // 躯干末端 = 躯干相机（固定挂 Link_Body4）
    case 1: child = "Link_LeftArm7";  break;   // 左臂末端
    case 2: child = "Link_RightArm7"; break;   // 右臂末端
    default: return false;
  }
  if (!tf_buffer_) return false;
  try {
    const auto t = tf_buffer_->lookupTransform("Link_Base", child, tf2::TimePointZero);
    out.header.frame_id = "Link_Base";
    out.pose.position.x = t.transform.translation.x;
    out.pose.position.y = t.transform.translation.y;
    out.pose.position.z = t.transform.translation.z;
    out.pose.orientation.x = t.transform.rotation.x;
    out.pose.orientation.y = t.transform.rotation.y;
    out.pose.orientation.z = t.transform.rotation.z;
    out.pose.orientation.w = t.transform.rotation.w;
    return true;
  } catch (const std::exception & e) {
    return false;
  }
}

void MoveitPanel::appendLog(const std::string & msg) {
  const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t0_).count();
  cmd_log_->appendPlainText(QString("[%1s] %2")
      .arg(t, 0, 'f', 1).arg(QString::fromStdString(msg)));
}

}  // namespace ylr1d_hmi