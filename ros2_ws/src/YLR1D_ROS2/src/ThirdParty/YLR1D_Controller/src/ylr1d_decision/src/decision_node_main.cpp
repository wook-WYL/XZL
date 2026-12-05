#include <rclcpp/rclcpp.hpp>
#include "ylr1d_decision/middle/decision_node.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_decision::DecisionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}