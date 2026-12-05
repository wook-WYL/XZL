#ifndef YLR1D_HMI__PANELS__ALGORITHM_GROUP_TAB_HPP_
#define YLR1D_HMI__PANELS__ALGORITHM_GROUP_TAB_HPP_

// 算法层单组标签页：监视一个控制器组的 5 个接口
//   /ctrl/<组>/input     （std_msgs/Float64MultiArray，期望，100Hz）
//   /ctrl/<组>/feedback  （ylr1d_perception/JointGroupEstimate，感知层，100Hz）
//   /ctrl/<组>/output    （std_msgs/Float64MultiArray，加速度 u，100Hz）
//   /ctrl/<组>/param     （组类别 *Params，参数展示，10Hz）
//   /ctrl/<组>/state     （组类别 *State，PID 状态，10Hz）
// 展示两块：① 健康表（每接口 Status/Rate/Age，含 input/output 维度校验）、
// ② 消息展示区（QComboBox 选 5 接口之一，下方 dump 该接口最近一帧格式化内容）。
//
// 界面风格参照控制层 HMI（hmi_window.cpp）：QGroupBox 卡片 + 主题色边框/标题、
// 表格交替行色去网格不可选中、QTabWidget documentMode（由 AlgorithmPanel 设置）。
//
// 模板类：ParamsT / StateT 为算法层组类别消息（PositionPid/Wheel/Arm 三族）。
// 不用 Q_OBJECT（模板类 + moc 冲突），刷新用内部 QTimer + lambda；ROS 回调与刷新
// 同跑在 GUI 线程（main 里 20ms spin_some），免锁。UI 文案全英文（WSL Qt 无 CJK
// 字体 → 乱码，见 common/topic_status.hpp）。
#include "ylr1d_hmi/common/topic_status.hpp"

#include "ylr1d_algorithm/msg/arm_params.hpp"
#include "ylr1d_algorithm/msg/arm_state.hpp"
#include "ylr1d_algorithm/msg/steering_params.hpp"
#include "ylr1d_algorithm/msg/steering_state.hpp"
#include "ylr1d_algorithm/msg/torso_params.hpp"
#include "ylr1d_algorithm/msg/torso_state.hpp"
#include "ylr1d_algorithm/msg/wheel_params.hpp"
#include "ylr1d_algorithm/msg/wheel_state.hpp"
#include "ylr1d_description/config/joint_config.hpp"
#include "ylr1d_perception/msg/joint_group_estimate.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <QAbstractItemView>
#include <QBrush>
#include <QColor>
#include <QComboBox>
#include <QFont>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <string>
#include <vector>

namespace ylr1d_hmi {

// ── 参数/状态格式化（按三族 overload，供 AlgorithmGroupTab dump 区渲染）──
QString formatParams(const ylr1d_algorithm::msg::SteeringParams & m);
QString formatState(const ylr1d_algorithm::msg::SteeringState & m);
QString formatParams(const ylr1d_algorithm::msg::TorsoParams & m);
QString formatState(const ylr1d_algorithm::msg::TorsoState & m);
QString formatParams(const ylr1d_algorithm::msg::WheelParams & m);
QString formatState(const ylr1d_algorithm::msg::WheelState & m);
QString formatParams(const ylr1d_algorithm::msg::ArmParams & m);
QString formatState(const ylr1d_algorithm::msg::ArmState & m);
/// input/output（Float64MultiArray）格式化：维度信息 + 数值列表。
QString formatInputOutput(const std_msgs::msg::Float64MultiArray & m);
/// feedback（JointGroupEstimate）格式化：关节名 + 位置/速度/加速度。
QString formatFeedback(const ylr1d_perception::msg::JointGroupEstimate & m);

/// 算法层单组标签页模板（ParamsT/StateT 为具体消息类型，见上 overload）。
/// color 为主题色（QGroupBox 卡片边框/标题用，参照控制层 HMI 风格）。
template <class ParamsT, class StateT>
class AlgorithmGroupTab : public QWidget {
public:
  AlgorithmGroupTab(rclcpp::Node::SharedPtr node, const std::string & group,
                    const char * params_type, const char * state_type,
                    const QString & color, QWidget * parent = nullptr);
  ~AlgorithmGroupTab() override = default;

private:
  void buildUi();
  void refresh();

  rclcpp::Node::SharedPtr node_;
  const ylr1d_description::JointGroupDef * def_{nullptr};
  std::string group_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr input_sub_;
  rclcpp::Subscription<ylr1d_perception::msg::JointGroupEstimate>::SharedPtr
      feedback_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr output_sub_;
  typename rclcpp::Subscription<ParamsT>::SharedPtr param_sub_;
  typename rclcpp::Subscription<StateT>::SharedPtr state_sub_;

  TopicStatus input_st_, feedback_st_, output_st_, param_st_, state_st_;
  std_msgs::msg::Float64MultiArray input_msg_, output_msg_;
  ylr1d_perception::msg::JointGroupEstimate feedback_msg_;
  ParamsT param_msg_;
  StateT state_msg_;
  bool input_have_{false}, feedback_have_{false}, output_have_{false};
  bool param_have_{false}, state_have_{false};

  QString color_;
  QTableWidget * health_{nullptr};
  QComboBox * msg_sel_{nullptr};
  QPlainTextEdit * dump_{nullptr};
  QTimer * refresh_timer_{nullptr};
  QString params_type_, state_type_;
};

// ── 模板实现（订阅创建 + UI 构建 + 刷新）──────────────────────────────
template <class ParamsT, class StateT>
AlgorithmGroupTab<ParamsT, StateT>::AlgorithmGroupTab(
    rclcpp::Node::SharedPtr node, const std::string & group,
    const char * params_type, const char * state_type, const QString & color,
    QWidget * parent)
    : QWidget(parent), node_(std::move(node)), group_(group), color_(color),
      params_type_(QString::fromLatin1(params_type)),
      state_type_(QString::fromLatin1(state_type)) {
  def_ = ylr1d_description::jointGroupFor(group_);
  const std::string base = "/ctrl/" + group_;
  input_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      base + "/input", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
        input_msg_ = *m;
        input_have_ = true;
        input_st_.touch();
      });
  feedback_sub_ =
      node_->create_subscription<ylr1d_perception::msg::JointGroupEstimate>(
          base + "/feedback", 10,
          [this](const ylr1d_perception::msg::JointGroupEstimate::SharedPtr m) {
            feedback_msg_ = *m;
            feedback_have_ = true;
            feedback_st_.touch();
          });
  output_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      base + "/output", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
        output_msg_ = *m;
        output_have_ = true;
        output_st_.touch();
      });
  param_sub_ = node_->create_subscription<ParamsT>(
      base + "/param", 10,
      [this](const typename ParamsT::SharedPtr m) {
        param_msg_ = *m;
        param_have_ = true;
        param_st_.touch();
      });
  state_sub_ = node_->create_subscription<StateT>(
      base + "/state", 10,
      [this](const typename StateT::SharedPtr m) {
        state_msg_ = *m;
        state_have_ = true;
        state_st_.touch();
      });
  buildUi();
  refresh_timer_ = new QTimer(this);
  refresh_timer_->start(250);
  QObject::connect(refresh_timer_, &QTimer::timeout, this,
                   [this]() { refresh(); });
  QObject::connect(msg_sel_, qOverload<int>(&QComboBox::currentIndexChanged),
                   this, [this](int) { refresh(); });
}

template <class ParamsT, class StateT>
void AlgorithmGroupTab<ParamsT, StateT>::buildUi() {
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(6, 6, 6, 6);
  layout->setSpacing(6);

  const QString card_style =
      QStringLiteral("QGroupBox{border:1px solid %1; border-radius:6px;"
                     " margin-top:10px;}"
                     "QGroupBox::title{subcontrol-origin:margin; left:8px;"
                     " padding:0 4px; color:%1; font-weight:bold;}")
          .arg(color_);

  // ── ① 健康表卡片 ──────────────────────────────────────────
  auto * health_card = new QGroupBox(QStringLiteral("Interface Health"), this);
  health_card->setStyleSheet(card_style);
  auto * health_lay = new QVBoxLayout(health_card);
  health_lay->setContentsMargins(6, 6, 6, 6);
  health_lay->setSpacing(4);

  health_ = new QTableWidget(5, 5, health_card);
  health_->setHorizontalHeaderLabels(
      {"Topic", "Type", "Status", "Rate (Hz)", "Age (s)"});
  health_->verticalHeader()->hide();
  health_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  health_->setSelectionMode(QAbstractItemView::NoSelection);
  health_->setFocusPolicy(Qt::NoFocus);
  health_->setAlternatingRowColors(true);
  health_->setShowGrid(false);
  health_->horizontalHeader()->setStretchLastSection(true);
  health_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  health_lay->addWidget(health_);
  layout->addWidget(health_card);

  // ── ② 消息展示卡片（QComboBox 选接口 + dump）────────────
  auto * msg_card = new QGroupBox(QStringLiteral("Message"), this);
  msg_card->setStyleSheet(card_style);
  auto * msg_lay = new QVBoxLayout(msg_card);
  msg_lay->setContentsMargins(6, 6, 6, 6);
  msg_lay->setSpacing(4);

  auto * sel_row = new QHBoxLayout();
  auto * sel_label = new QLabel(QStringLiteral("Show:"), msg_card);
  sel_label->setStyleSheet(QStringLiteral("color:%1; font-weight:bold;")
                               .arg(color_));
  msg_sel_ = new QComboBox(msg_card);
  msg_sel_->addItems({QStringLiteral("input"), QStringLiteral("feedback"),
                      QStringLiteral("output"), QStringLiteral("param"),
                      QStringLiteral("state")});
  sel_row->addWidget(sel_label);
  sel_row->addWidget(msg_sel_);
  sel_row->addStretch(1);
  msg_lay->addLayout(sel_row);

  dump_ = new QPlainTextEdit(msg_card);
  dump_->setReadOnly(true);
  dump_->setLineWrapMode(QPlainTextEdit::NoWrap);
  QFont mono(QStringLiteral("monospace"));
  mono.setStyleHint(QFont::TypeWriter);
  dump_->setFont(mono);
  msg_lay->addWidget(dump_, /*stretch=*/1);
  layout->addWidget(msg_card, /*stretch=*/1);
}

template <class ParamsT, class StateT>
void AlgorithmGroupTab<ParamsT, StateT>::refresh() {
  const struct Row {
    const char * topic;
    QString type;
    double threshold_s;
    const TopicStatus * st;
  } rows[5] = {
      {"input", QStringLiteral("Float64MultiArray"), 0.5, &input_st_},
      {"feedback", QStringLiteral("JointGroupEstimate"), 0.5, &feedback_st_},
      {"output", QStringLiteral("Float64MultiArray"), 0.5, &output_st_},
      {"param", params_type_, 2.0, &param_st_},
      {"state", state_type_, 2.0, &state_st_},
  };

  for (int r = 0; r < 5; ++r) {
    const auto & st = *rows[r].st;
    const auto set = [this, r](int c, const QString & t) {
      health_->setItem(r, c, new QTableWidgetItem(t));
    };
    set(0, QString::fromLatin1(rows[r].topic));
    set(1, rows[r].type);

    QString status;
    if (st.count == 0) {
      status = QStringLiteral("NO DATA");
    } else if (st.ageSeconds() > rows[r].threshold_s) {
      status = QStringLiteral("STALE");
    } else {
      status = QStringLiteral("OK");
    }
    const bool dim_err =
        (r == 0 && input_have_ && def_ &&
         input_msg_.data.size() != def_->count) ||
        (r == 2 && output_have_ && def_ &&
         output_msg_.data.size() != def_->count);
    if (dim_err) status += QStringLiteral(" DIM ERR");
    auto * item = new QTableWidgetItem(status);
    if (status.startsWith(QStringLiteral("OK"))) {
      item->setForeground(QBrush(QColor(0, 160, 0)));
    } else if (status.startsWith(QStringLiteral("STALE"))) {
      item->setForeground(QBrush(QColor(200, 0, 0)));
    } else if (status.startsWith(QStringLiteral("NO DATA"))) {
      item->setForeground(QBrush(QColor(120, 120, 120)));
    } else {  // DIM ERR
      item->setForeground(QBrush(QColor(200, 120, 0)));
    }
    health_->setItem(r, 2, item);

    set(3, st.count <= 1 ? QStringLiteral("-")
                         : QString::number(st.rateHz(), 'f', 1));
    set(4, st.count == 0 ? QStringLiteral("-")
                         : QString::number(st.ageSeconds(), 'f', 2));
  }

  // 消息展示区：只显示下拉选中的那个接口最近一帧内容。
  const QString head =
      QStringLiteral("== /ctrl/") + QString::fromStdString(group_) +
      QStringLiteral("/") + msg_sel_->currentText() + QStringLiteral(" ==\n");
  QString body;
  switch (msg_sel_->currentIndex()) {
    case 0:  // input
      body = input_have_ ? formatInputOutput(input_msg_)
                         : QStringLiteral("(no message)\n");
      break;
    case 1:  // feedback
      body = feedback_have_ ? formatFeedback(feedback_msg_)
                            : QStringLiteral("(no message)\n");
      break;
    case 2:  // output
      body = output_have_ ? formatInputOutput(output_msg_)
                          : QStringLiteral("(no message)\n");
      break;
    case 3:  // param
      body = param_have_ ? formatParams(param_msg_)
                         : QStringLiteral("(no message)\n");
      break;
    default:  // state
      body = state_have_ ? formatState(state_msg_)
                         : QStringLiteral("(no message)\n");
      break;
  }
  dump_->setPlainText(head + body);
}

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__ALGORITHM_GROUP_TAB_HPP_
