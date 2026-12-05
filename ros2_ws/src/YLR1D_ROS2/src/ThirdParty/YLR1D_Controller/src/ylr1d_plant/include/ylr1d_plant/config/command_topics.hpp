#ifndef YLR1D_PLANT__CONFIG__COMMAND_TOPICS_HPP_
#define YLR1D_PLANT__CONFIG__COMMAND_TOPICS_HPP_

namespace ylr1d_plant {

// 物理层命令话题（ForwardCommandController / ros2_control 命令接口），
// 由物理层仿真组件（plant_sim）发布；命令话题常量为物理层配置（单一来源）。
inline constexpr const char * kSteeringTopic = "/chassis_steering_controller/commands";
inline constexpr const char * kWheelTopic = "/chassis_wheels_controller/commands";
inline constexpr const char * kTorsoTopic = "/torso_controller/commands";
inline constexpr const char * kLeftArmTopic = "/left_arm_controller/commands";
inline constexpr const char * kRightArmTopic = "/right_arm_controller/commands";

}  // namespace ylr1d_plant

#endif  // YLR1D_PLANT__CONFIG__COMMAND_TOPICS_HPP_
