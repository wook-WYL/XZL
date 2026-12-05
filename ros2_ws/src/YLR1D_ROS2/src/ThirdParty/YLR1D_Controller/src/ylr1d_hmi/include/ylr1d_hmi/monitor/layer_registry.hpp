#ifndef YLR1D_HMI__MONITOR__LAYER_REGISTRY_HPP_
#define YLR1D_HMI__MONITOR__LAYER_REGISTRY_HPP_

// 层注册表：新版 monitor 的唯一"半写死"结构（见 docs/development.md）。
//   - 写死（框架）：分层 + 每层核心节点 + 层健康话题 + 重启目标；
//   - 不写死（内容）：具体算法、topic 内容、感知实现——monitor 不关心，不展示。
// 新增/替换核心节点只改本表，monitor 代码零改动；非核心节点由 Other 页动态兜底。
// 清单与 launch 对齐：plant（gazebo_position）、control+algorithm（sim_controller/
// control）、perception（perception.launch.py 仅关节清洗链路）、translate、hmi。

#include <string>
#include <vector>

namespace ylr1d_hmi {

/// 一层注册项。
struct LayerSpec {
  const char * id;                        // 稳定 id（tab 键 / 日志）
  const char * title;                     // 标签页标题
  std::vector<const char *> core_nodes;   // 核心节点（graph 短名，basename 匹配）
  std::vector<const char *> health_topics;// 层健康话题（空 = 该层无健康话题，如 algorithm/translate）
  std::vector<const char *> restart_procs;// 层重启：pkill -f 模式（字符类）。空 = 无 respawn 不可重启
  bool optional{false};                   // 该层是否只在部分 launch 存在（缺失不报红）
};

inline const LayerSpec kLayers[] = {
  {"plant", "Plant",
   {"robot_state_publisher", "gazebo_ros2_control", "controller_manager", "plant_sim"},
   {"/health/plant_sim"},
   {"plant_container"},
   false},
  // control 与 algorithm 同容器（arm/chassis，sim_controller.launch.py 捆绑），
  // 重启粒度 = 容器：kill 容器 → B3 respawn 自动拉起（含同容器算法节点）。
  {"control", "Control",
   {"arm_control", "chassis_control"},
   {"/health/arm_control", "/health/chassis_control"},
   {"arm_sim_container", "chassis_sim_container"},
   false},
  {"algorithm", "Algorithm",
   {"steering_sim", "wheels_sim", "torso_sim", "left_arm_sim", "right_arm_sim"},
   {},
   {"arm_sim_container", "chassis_sim_container"},
   false},
  // perception：核心 = 接收层（sensor_proxy 层级，5 类接收节点）+ 关节清洗 + 健康聚合
  // （用户 2026-08-15：至少包含到 sensor_proxy 层级，这些都是核心节点）。
  // estimator / wheel_odometry / dispatch（control_feedback_guard / sensor_dispatch）
  // 属高级感知/分发，可替换可继续开发，不列为核心。健康话题由 health_aggregator 发布。
  {"perception", "Perception",
   {"image_receiver", "camera_info_receiver", "point_cloud_receiver",
    "laser_scan_receiver", "imu_receiver", "joint_state_receiver", "health_aggregator"},
   {"/perception/health"},
   {},   // 独立节点无 respawn → 不提供层重启
   false},
  // translate：仅在 bringup_translate / translate.launch.py 下存在 → optional。
  {"translate", "Translate",
   {"translate_server"},
   {},
   {"translate_container"},
   true},
  // hmi：各 HMI 节点（部分仅特定 launch 存在 → 各自 optional 处理：整层 optional）。
  {"hmi", "HMI",
   {"ylr1d_hmi_control", "ylr1d_hmi_sensor", "ylr1d_hmi_algorithm",
    "ylr1d_hmi_monitor", "ylr1d_hmi_translate"},
   {},
   {},   // GUI 独立进程，无 respawn，不提供层重启
   true},
};

inline constexpr std::size_t kLayerCount = sizeof(kLayers) / sizeof(kLayers[0]);

/// 层 id → 注册项（找不到返回 nullptr）。
inline const LayerSpec * layerById(const std::string & id) {
  for (const auto & l : kLayers) {
    if (id == l.id) return &l;
  }
  return nullptr;
}

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__MONITOR__LAYER_REGISTRY_HPP_