// plan_client 独立可执行（调试 / 单测用；composition 用 plan_client_component）
#include <rclcpp/rclcpp.hpp>
#include "ylr1d_decision/bottom/plan_client.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_decision::PlanClient>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}