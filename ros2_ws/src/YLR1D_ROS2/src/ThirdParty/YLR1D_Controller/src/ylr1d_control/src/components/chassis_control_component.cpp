// 组件注册（composition 捆绑用）：chassis_control 注册为 rclcpp_components 组件。
// 独立可执行 chassis_control（main_chassis.cpp + nodes/chassis_control_node.cpp）不链接本文件，完整保留。
#include "ylr1d_control/nodes/chassis_control_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ylr1d_control::ChassisControlNode)
