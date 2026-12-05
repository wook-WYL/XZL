#include <rclcpp/rclcpp.hpp>
#include "ylr1d_decision/top/mission_server.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ylr1d_decision::MissionServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}