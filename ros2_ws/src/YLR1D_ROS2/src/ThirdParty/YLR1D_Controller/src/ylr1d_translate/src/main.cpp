// 转译层独立可执行入口：构造并 spin TranslateNode（与 composition 组件共用同一节点类）。
#include <rclcpp/rclcpp.hpp>

#include "ylr1d_translate/translate_node.hpp"

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_translate::TranslateNode>());
  rclcpp::shutdown();
  return 0;
}
