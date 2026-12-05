// ylr1d_decision 中层 —— BT 叶子节点（对应两个演示任务，v3）
//   NavigateToPose：读 map->Link_Base 当前位姿 + (dx,dy,dtheta) -> 绝对目标 -> /decision/plan/navigate
//   MoveItMove：读 Link_Base->末端 当前位姿 + 平移增量 + Δrpy 四元数合成 -> 绝对位姿 -> /decision/plan/moveit
#pragma once

#include "behaviortree_cpp_v3/action_node.h"    // BT::AsyncActionNode
#include "behaviortree_cpp_v3/blackboard.h"
#include "behaviortree_cpp_v3/tree_node.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>

#include <ylr1d_decision/action/plan_navigate.hpp>
#include <ylr1d_decision/action/plan_move_it.hpp>

#include <memory>
#include <string>

namespace ylr1d_decision {

// BT 叶子节点共享上下文（注入：节点、内部 action client、TF buffer）
struct BtContext {
  rclcpp::Node * node{nullptr};
  rclcpp_action::Client<ylr1d_decision::action::PlanNavigate>::SharedPtr plan_nav;
  rclcpp_action::Client<ylr1d_decision::action::PlanMoveIt>::SharedPtr plan_moveit;
  tf2_ros::Buffer * tf{nullptr};
};

class NavigateToPoseNode : public BT::AsyncActionNode {
public:
  NavigateToPoseNode(const std::string & name, const BT::NodeConfiguration & config,
                     std::shared_ptr<BtContext> ctx);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

private:
  std::shared_ptr<BtContext> ctx_;
};

class MoveItMoveNode : public BT::AsyncActionNode {
public:
  MoveItMoveNode(const std::string & name, const BT::NodeConfiguration & config,
                 std::shared_ptr<BtContext> ctx);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

private:
  std::shared_ptr<BtContext> ctx_;
};

class TorsoAimNode : public BT::AsyncActionNode {
public:
  TorsoAimNode(const std::string & name, const BT::NodeConfiguration & config,
               std::shared_ptr<BtContext> ctx);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

private:
  std::shared_ptr<BtContext> ctx_;
};

}  // namespace ylr1d_decision