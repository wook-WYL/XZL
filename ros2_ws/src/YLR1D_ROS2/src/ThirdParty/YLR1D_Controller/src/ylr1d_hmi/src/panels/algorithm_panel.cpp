// 算法层 HMI 面板实现：5 个控制器各一个标签页（AlgorithmGroupTab 具体实例化）
// + param/state 消息格式化（按三族 overload）。
#include "ylr1d_hmi/panels/algorithm_panel.hpp"
#include "ylr1d_hmi/panels/algorithm_group_tab.hpp"

#include "ylr1d_algorithm/msg/arm_params.hpp"
#include "ylr1d_algorithm/msg/arm_state.hpp"
#include "ylr1d_algorithm/msg/pid_param.hpp"
#include "ylr1d_algorithm/msg/pid_state.hpp"
#include "ylr1d_algorithm/msg/steering_params.hpp"
#include "ylr1d_algorithm/msg/steering_state.hpp"
#include "ylr1d_algorithm/msg/torso_params.hpp"
#include "ylr1d_algorithm/msg/torso_state.hpp"
#include "ylr1d_algorithm/msg/wheel_params.hpp"
#include "ylr1d_algorithm/msg/wheel_state.hpp"

#include <QString>
#include <QVBoxLayout>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace ylr1d_hmi {

namespace {

QString pidParamText(const ylr1d_algorithm::msg::PidParam & p) {
  return QStringLiteral("kp=%1 ki=%2 kd=%3 out_lim=%4")
      .arg(p.kp, 0, 'f', 4)
      .arg(p.ki, 0, 'f', 4)
      .arg(p.kd, 0, 'f', 4)
      .arg(p.output_limit, 0, 'f', 4);
}

QString pidStateText(const ylr1d_algorithm::msg::PidState & s) {
  QString intg;
  for (const double v : s.integral) intg += QString::number(v, 'f', 4) + ' ';
  QString pe;
  for (const double v : s.prev_error) pe += QString::number(v, 'f', 4) + ' ';
  return QStringLiteral("integral=[%1] prev_error=[%2]")
      .arg(intg.trimmed(), pe.trimmed());
}

/// 关节级限位行（数组长度与 joint_names 对齐；越界防御显示 '-'）。
QString limitRow(const std::vector<std::string> & names,
                 const std::vector<double> & lo,
                 const std::vector<double> & up,
                 const std::vector<double> & vel,
                 const std::vector<double> & acc,
                 std::size_t j) {
  const auto at = [](const std::vector<double> & v, std::size_t i) {
    return i < v.size() ? QString::number(v[i], 'f', 4) : QStringLiteral("-");
  };
  return QStringLiteral("    %1 : lower=%2 upper=%3 max_vel=%4 max_accel=%5\n")
      .arg(j < names.size() ? QString::fromStdString(names[j])
                            : QStringLiteral("?"))
      .arg(at(lo, j))
      .arg(at(up, j))
      .arg(at(vel, j))
      .arg(at(acc, j));
}

// ── 位置型族（steering / torso 共用结构：whole + joints[] + 关节级限位）──
template <class PosParamsT>
QString formatPositionParams(const PosParamsT & m) {
  QString s = QStringLiteral("name=%1 joints=%2\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()));
  s += QStringLiteral("  whole : ") + pidParamText(m.whole) + '\n';
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidParamText(m.joints[j]) + '\n';
  }
  s += QStringLiteral("  limits:\n");
  for (std::size_t j = 0; j < m.joint_names.size(); ++j) {
    s += limitRow(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                  m.max_accel, j);
  }
  return s;
}

template <class PosStateT>
QString formatPositionState(const PosStateT & m) {
  QString s = QStringLiteral("name=%1 joints=%2\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()));
  s += QStringLiteral("  whole : ") + pidStateText(m.whole) + '\n';
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidStateText(m.joints[j]) + '\n';
  }
  return s;
}

// ── 速度型族（wheels：仅 joints[]，无 whole）──
QString formatWheelParams(const ylr1d_algorithm::msg::WheelParams & m) {
  QString s = QStringLiteral("name=%1 joints=%2\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()));
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidParamText(m.joints[j]) + '\n';
  }
  s += QStringLiteral("  limits:\n");
  for (std::size_t j = 0; j < m.joint_names.size(); ++j) {
    s += limitRow(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                  m.max_accel, j);
  }
  return s;
}

QString formatWheelState(const ylr1d_algorithm::msg::WheelState & m) {
  QString s = QStringLiteral("name=%1 joints=%2\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()));
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidStateText(m.joints[j]) + '\n';
  }
  return s;
}

// ── 臂型族（left/right_arm 共用：whole + joints[] + gripper[] + 关节级限位）──
QString formatArmParams(const ylr1d_algorithm::msg::ArmParams & m) {
  QString s = QStringLiteral("name=%1 joints=%2 gripper=%3\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()))
                  .arg(static_cast<int>(m.gripper.size()));
  s += QStringLiteral("  whole : ") + pidParamText(m.whole) + '\n';
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidParamText(m.joints[j]) + '\n';
  }
  for (std::size_t j = 0; j < m.gripper.size(); ++j) {
    s += QStringLiteral("  gripper[%1] : ").arg(static_cast<int>(j)) +
         pidParamText(m.gripper[j]) + '\n';
  }
  s += QStringLiteral("  limits:\n");
  for (std::size_t j = 0; j < m.joint_names.size(); ++j) {
    s += limitRow(m.joint_names, m.lower_limit, m.upper_limit, m.max_vel,
                  m.max_accel, j);
  }
  return s;
}

QString formatArmState(const ylr1d_algorithm::msg::ArmState & m) {
  QString s = QStringLiteral("name=%1 joints=%2 gripper=%3\n")
                  .arg(QString::fromStdString(m.name))
                  .arg(static_cast<int>(m.joints.size()))
                  .arg(static_cast<int>(m.gripper.size()));
  s += QStringLiteral("  whole : ") + pidStateText(m.whole) + '\n';
  for (std::size_t j = 0; j < m.joints.size(); ++j) {
    s += QStringLiteral("  joints[%1] : ").arg(static_cast<int>(j)) +
         pidStateText(m.joints[j]) + '\n';
  }
  for (std::size_t j = 0; j < m.gripper.size(); ++j) {
    s += QStringLiteral("  gripper[%1] : ").arg(static_cast<int>(j)) +
         pidStateText(m.gripper[j]) + '\n';
  }
  return s;
}

}  // namespace

// ── input/output（Float64MultiArray）：维度信息 + 数值列表 ──
QString formatInputOutput(const std_msgs::msg::Float64MultiArray & m) {
  QString s = QStringLiteral("dims=%1 size=%2\n")
                  .arg(static_cast<int>(m.layout.dim.size()))
                  .arg(static_cast<int>(m.data.size()));
  for (std::size_t i = 0; i < m.layout.dim.size(); ++i) {
    const auto & d = m.layout.dim[i];
    s += QStringLiteral("  dim[%1] : label=%2 size=%3 stride=%4\n")
             .arg(static_cast<int>(i))
             .arg(QString::fromStdString(d.label))
             .arg(static_cast<int>(d.size))
             .arg(static_cast<int>(d.stride));
  }
  QString vals;
  for (const double v : m.data) vals += QString::number(v, 'f', 4) + ' ';
  s += QStringLiteral("  values : [%1]\n").arg(vals.trimmed());
  return s;
}

// ── feedback（JointGroupEstimate）：关节名 + 位置/速度/加速度 ──
QString formatFeedback(const ylr1d_perception::msg::JointGroupEstimate & m) {
  QString s = QStringLiteral("group=%1 joints=%2\n")
                  .arg(QString::fromStdString(m.group_name))
                  .arg(static_cast<int>(m.joint_names.size()));
  QString names, pos, vel, acc;
  for (const auto & n : m.joint_names) names += QString::fromStdString(n) + ' ';
  for (const double v : m.position) pos += QString::number(v, 'f', 4) + ' ';
  for (const double v : m.velocity) vel += QString::number(v, 'f', 4) + ' ';
  for (const double v : m.acceleration)
    acc += QString::number(v, 'f', 4) + ' ';
  s += QStringLiteral("  joint_names : [%1]\n").arg(names.trimmed());
  s += QStringLiteral("  position    : [%1]\n").arg(pos.trimmed());
  s += QStringLiteral("  velocity    : [%1]\n").arg(vel.trimmed());
  s += QStringLiteral("  accel       : [%1]\n").arg(acc.trimmed());
  return s;
}

// ── overload：位置型族（steering/torso）────────────
QString formatParams(const ylr1d_algorithm::msg::SteeringParams & m) {
  return formatPositionParams(m);
}
QString formatState(const ylr1d_algorithm::msg::SteeringState & m) {
  return formatPositionState(m);
}
QString formatParams(const ylr1d_algorithm::msg::TorsoParams & m) {
  return formatPositionParams(m);
}
QString formatState(const ylr1d_algorithm::msg::TorsoState & m) {
  return formatPositionState(m);
}
// ── overload：速度型族（wheels）────────────────────
QString formatParams(const ylr1d_algorithm::msg::WheelParams & m) {
  return formatWheelParams(m);
}
QString formatState(const ylr1d_algorithm::msg::WheelState & m) {
  return formatWheelState(m);
}
// ── overload：臂型族（left/right_arm 共用类型）────────
QString formatParams(const ylr1d_algorithm::msg::ArmParams & m) {
  return formatArmParams(m);
}
QString formatState(const ylr1d_algorithm::msg::ArmState & m) {
  return formatArmState(m);
}

AlgorithmPanel::AlgorithmPanel(rclcpp::Node::SharedPtr node, QWidget * parent)
    : QWidget(parent), node_(std::move(node)) {
  auto * layout = new QVBoxLayout(this);
  tabs_ = new QTabWidget(this);
  tabs_->setDocumentMode(true);
  // 组类别消息：位置型（steering/torso）/速度型（wheels）/臂型（left/right_arm）。
  // 主题色参照控制层 HMI 色板（hmi_window.cpp tab_specs）：steering 蓝/wheels
  // 绿/torso 橙/left 紫/right 红。
  tabs_->addTab(new AlgorithmGroupTab<ylr1d_algorithm::msg::SteeringParams,
                                      ylr1d_algorithm::msg::SteeringState>(
                    node_, "steering", "SteeringParams", "SteeringState",
                    QStringLiteral("#2d6cdf")),
                QStringLiteral("steering"));
  tabs_->addTab(new AlgorithmGroupTab<ylr1d_algorithm::msg::WheelParams,
                                      ylr1d_algorithm::msg::WheelState>(
                    node_, "wheels", "WheelParams", "WheelState",
                    QStringLiteral("#1e9e4a")),
                QStringLiteral("wheels"));
  tabs_->addTab(new AlgorithmGroupTab<ylr1d_algorithm::msg::TorsoParams,
                                      ylr1d_algorithm::msg::TorsoState>(
                    node_, "torso", "TorsoParams", "TorsoState",
                    QStringLiteral("#e07b00")),
                QStringLiteral("torso"));
  tabs_->addTab(new AlgorithmGroupTab<ylr1d_algorithm::msg::ArmParams,
                                      ylr1d_algorithm::msg::ArmState>(
                    node_, "left_arm", "ArmParams", "ArmState",
                    QStringLiteral("#8e44ad")),
                QStringLiteral("left_arm"));
  tabs_->addTab(new AlgorithmGroupTab<ylr1d_algorithm::msg::ArmParams,
                                      ylr1d_algorithm::msg::ArmState>(
                    node_, "right_arm", "ArmParams", "ArmState",
                    QStringLiteral("#c0392b")),
                QStringLiteral("right_arm"));
  layout->addWidget(tabs_);
}

}  // namespace ylr1d_hmi
