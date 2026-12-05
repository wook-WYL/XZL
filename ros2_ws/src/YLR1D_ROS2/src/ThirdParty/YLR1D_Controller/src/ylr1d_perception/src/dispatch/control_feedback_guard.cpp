// control_feedback_guard —— 分发层守卫节点（控制层反馈链路对外出口）。
#include "ylr1d_perception/dispatch/control_feedback_guard.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::ControlFeedbackGuard>());
  rclcpp::shutdown();
  return 0;
}
