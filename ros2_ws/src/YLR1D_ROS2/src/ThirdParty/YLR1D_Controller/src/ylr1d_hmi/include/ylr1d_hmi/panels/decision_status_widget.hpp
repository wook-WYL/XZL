#ifndef YLR1D_HMI__PANELS__DECISION_STATUS_WIDGET_HPP_
#define YLR1D_HMI__PANELS__DECISION_STATUS_WIDGET_HPP_

// 决策层系统状态 Widget（2026-08-21，决策层 v3）——展示决策层相关节点的"基本状况"
// （在线 + 任务/健康话题新鲜度），供 rviz 面板（DecisionStatusPanel）使用。
// 与 NavStatusWidget / MoveitStatusWidget 对称，遵循 rviz2 管系统稳定性的职责划分。
//
// 展示内容：
//   1. 决策层节点：mission_server / decision / plan_client 在线（get_node_names 2s 轮询）；
//   2. 任务状态：/decision/status（当前任务 + 阶段）与 /decision/health 新鲜度（500ms 心跳）。

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <QWidget>
#include <QLabel>
#include <QTimer>

#include <memory>
#include <set>
#include <string>

#include "ylr1d_hmi/common/topic_status.hpp"

namespace ylr1d_hmi {

class DecisionStatusWidget : public QWidget {
  Q_OBJECT
public:
  explicit DecisionStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void refresh();

private:
  void updateLabels();
  static QString nodeLine(const std::string & name, const std::set<std::string> & online);
  static QString dataText(const TopicStatus & s, double stale_thresh);

  rclcpp::Node::SharedPtr node_;
  QTimer * timer_;

  QLabel * nodes_label_;   // 决策层节点在线
  QLabel * task_label_;    // /decision/status（当前任务 + 阶段）
  QLabel * health_label_;  // /decision/health 新鲜度

  TopicStatus status_topic_;
  TopicStatus health_topic_;
  std::string last_status_{"-"};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr health_sub_;
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__DECISION_STATUS_WIDGET_HPP_