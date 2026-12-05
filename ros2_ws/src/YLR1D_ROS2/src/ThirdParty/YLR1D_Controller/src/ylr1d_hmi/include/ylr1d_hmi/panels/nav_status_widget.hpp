#ifndef YLR1D_HMI__PANELS__NAV_STATUS_WIDGET_HPP_
#define YLR1D_HMI__PANELS__NAV_STATUS_WIDGET_HPP_

// 导航系统状态 Widget（规划层 P2，2026-08-16）——展示三类相关节点的"基本状况"
// （在线 + 关键数据新鲜度），供 rviz 面板（NavStatusPanel）与规划 HMI（PlanPanel）共用。
//
// 三类（用户要求）：
//   1. nav2 本体：planner_server / controller_server / bt_navigator / behavior_server
//      （lifecycle 节点，无持续心跳话题 → 以"节点在线"判定基本状况）；
//   2. plan 层指令转换：cmd_vel_bridge（在线 + /cmd_vel 是否有 nav2 输出在转发）；
//   3. perception nav 相关：map_server / amcl / ekf_filter_node（在线 + 各自关键话题
//      新鲜度）+ 感知层整体健康（/perception/health）。
//
// 判定：节点在线 = get_node_names()（2s 轮询）含该节点名；数据新鲜度 = TopicStatus
// （age < 阈值显示"活跃"，超阈值显示"停滞"，从未收到显示"无数据"）。
// 线程约定：与 monitor/plan 面板一致——GUI 线程 QTimer 驱动，无锁。

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <QWidget>
#include <QLabel>
#include <QTimer>

#include <memory>
#include <set>
#include <string>

#include "ylr1d_hmi/common/topic_status.hpp"

namespace ylr1d_hmi {

class NavStatusWidget : public QWidget {
  Q_OBJECT
public:
  explicit NavStatusWidget(rclcpp::Node::SharedPtr node, QWidget * parent = nullptr);

private slots:
  void refresh();

private:
  void updateLabels();
  // 节点在线文字（在线="● 名"，离线="○ 名 (offline)"）
  static QString nodeLine(const std::string & name, const std::set<std::string> & online);
  // 数据新鲜度文字（活跃 / 停滞 Xs / 无数据）
  static QString dataText(const TopicStatus & s, double stale_thresh);

  rclcpp::Node::SharedPtr node_;
  QTimer * timer_;

  QLabel * nav2_label_;    // nav2 本体
  QLabel * plan_label_;    // plan 层指令转换
  QLabel * percep_label_;  // perception nav 相关

  // 关键话题新鲜度
  TopicStatus amcl_status_;    // /amcl_pose（amcl 输出）
  TopicStatus odom_status_;    // /odom（ekf 输出）
  TopicStatus cmd_vel_status_; // /cmd_vel（nav2 → bridge）

  // 订阅
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__PANELS__NAV_STATUS_WIDGET_HPP_