// 组件注册（composition 捆绑用）：translate_server 注册为 rclcpp_components 组件。
// 独立可执行 translate_server（src/main.cpp + src/translate_node.cpp）不链接本文件，完整保留。
#include "ylr1d_translate/translate_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ylr1d_translate::TranslateNode)
