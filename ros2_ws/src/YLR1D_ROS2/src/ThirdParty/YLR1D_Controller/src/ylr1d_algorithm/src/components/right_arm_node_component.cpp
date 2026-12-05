// 组件注册（composition 捆绑用）：把三合一节点注册为 rclcpp_components 组件。
// 独立可执行 right_arm_sim_node（src/nodes/right_arm_node.cpp 含 main）不链接本文件，完整保留。
#include "ylr1d_algorithm/right_arm_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ylr1d_algorithm::RightArmSimNode)
