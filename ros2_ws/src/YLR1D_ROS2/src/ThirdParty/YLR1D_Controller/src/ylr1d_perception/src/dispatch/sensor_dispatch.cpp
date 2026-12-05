// sensor_dispatch —— 分发层直通出口节点（27 路传感器恒等转发 + 关节全量/5 组拆分）。
#include "ylr1d_perception/dispatch/sensor_dispatch.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::SensorDispatch>());
  rclcpp::shutdown();
  return 0;
}
