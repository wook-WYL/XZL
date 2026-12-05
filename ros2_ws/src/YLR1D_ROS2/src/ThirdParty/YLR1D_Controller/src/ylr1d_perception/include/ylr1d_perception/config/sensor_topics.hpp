#ifndef YLR1D_PERCEPTION__CONFIG__SENSOR_TOPICS_HPP_
#define YLR1D_PERCEPTION__CONFIG__SENSOR_TOPICS_HPP_

#include "ylr1d_description/config/sensor_topics.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace ylr1d_perception {

/// 传感器类型标签（5 类接收节点按此选择订阅/发布的 ROS 消息类型，一节点一种类型）。
enum class SensorKind {
  Image = 0,
  CameraInfo = 1,
  PointCloud2 = 2,
  LaserScan = 3,
  Imu = 4,
};

/// 传感器规格：label（显示名）+ topic（话题字符串单一来源 ylr1d_description）
/// + kind（消息类型）+ expected_hz（断流检测 STALE 判定基准，同样单一来源）。
struct SensorTopicSpec {
  const char * label;      // 显示名
  const char * topic;      // 原始话题（Gazebo）
  SensorKind kind;         // 消息类型
  double expected_hz;      // 预期频率
  const char * frame;      // 传感器正确 TF 静态帧（2026-08-16：gazebo_ros 插件
                           // frame_name 未生效输出父链 Link_Base，接收层按此修正转发）
};

/// 转发话题前缀（批次 3 对外；批次 4 起接收层输出改内部 /perception_self/sensors/*，
/// 对外 /perception/sensors/* 由分发层 sensor_dispatch 发布）。
inline constexpr const char * kPerceptionPrefix = "/perception/sensors";

/// 内部转发话题前缀（接收层输出，E1 约定内部 /perception_self/）。各接收节点把
/// Gazebo 原始话题恒等转发到这里，供分发层订阅后对外发布。
inline constexpr const char * kPerceptionSelfSensorsPrefix = "/perception_self/sensors";

/// /radar/scan → /perception/sensors/radar/scan（去原始话题开头的 /）。
inline std::string perceptionTopic(const std::string & topic) {
  std::string t = topic;
  if (!t.empty() && t[0] == '/') t.erase(t.begin());
  return std::string(kPerceptionPrefix) + "/" + t;
}

/// /radar/scan → /perception_self/sensors/radar/scan（接收层内部输出，分发层订阅）。
inline std::string internalSensorTopic(const std::string & topic) {
  std::string t = topic;
  if (!t.empty() && t[0] == '/') t.erase(t.begin());
  return std::string(kPerceptionSelfSensorsPrefix) + "/" + t;
}

/// HMI 关节分组对外话题前缀（sensor_dispatch 输出：/perception/hmi/joints/<组名>，
/// 类型 sensor_msgs/JointState，纯原始内容、不含 TD 估计）。
inline constexpr const char * kHmiJointsPrefix = "/perception/hmi/joints";

/// steering → /perception/hmi/joints/steering。
inline std::string hmiJointTopic(const std::string & group) {
  return std::string(kHmiJointsPrefix) + "/" + group;
}

/// 估计输出内部话题（estimator → control_feedback_guard，对外 /perception/joint_state
/// 由 guard 发布）。
inline constexpr const char * kEstimateSelfTopic = "/perception_self/joint_state";

/// C1 轮式里程计输出内部话题（wheel_odometry 发布；对外由分发层转发，
/// 批次 4 约定对外话题仅分发层发布）。
inline constexpr const char * kOdometrySelfTopic = "/perception_self/odometry";

/// 里程计对外话题（B4：sensor_dispatch 转发，批次 4 约定对外 /perception/* 仅分发层发布）。
inline constexpr const char * kOdometryExternalTopic = "/perception/odometry";

/// 全部传感器规格（27 路）。话题字符串与帧率统一引用 ylr1d_description
/// `sensor_topics.hpp`（单一来源），此处只保留感知层元数据（kind / 转发命名）。
inline constexpr SensorTopicSpec kSensorSpecs[] = {
  // global 相机
  {"Global RGB",           ylr1d_description::kCameras[0].rgb,         SensorKind::Image,       ylr1d_description::kCameras[0].image_hz, ylr1d_description::kCameraFrames[0]},
  {"Global RGB Info",      ylr1d_description::kCameras[0].rgb_info,    SensorKind::CameraInfo,  ylr1d_description::kCameras[0].image_hz, ylr1d_description::kCameraFrames[0]},
  {"Global Depth",         ylr1d_description::kCameras[0].depth,       SensorKind::Image,       ylr1d_description::kCameras[0].image_hz, ylr1d_description::kCameraFrames[0]},
  {"Global Depth Info",    ylr1d_description::kCameras[0].depth_info,  SensorKind::CameraInfo,  ylr1d_description::kCameras[0].image_hz, ylr1d_description::kCameraFrames[0]},
  {"Global Depth Cloud",   ylr1d_description::kCameras[0].depth_cloud, SensorKind::PointCloud2, ylr1d_description::kCameras[0].image_hz, ylr1d_description::kCameraFrames[0]},
  {"Global IR",            ylr1d_description::kCameras[0].ir,          SensorKind::Image,       ylr1d_description::kCameras[0].ir_hz, ylr1d_description::kCameraFrames[0]},
  {"Global IR Info",       ylr1d_description::kCameras[0].ir_info,     SensorKind::CameraInfo,  ylr1d_description::kCameras[0].ir_hz, ylr1d_description::kCameraFrames[0]},
  // left 相机
  {"Left RGB",             ylr1d_description::kCameras[1].rgb,         SensorKind::Image,       ylr1d_description::kCameras[1].image_hz, ylr1d_description::kCameraFrames[1]},
  {"Left RGB Info",        ylr1d_description::kCameras[1].rgb_info,    SensorKind::CameraInfo,  ylr1d_description::kCameras[1].image_hz, ylr1d_description::kCameraFrames[1]},
  {"Left Depth",           ylr1d_description::kCameras[1].depth,       SensorKind::Image,       ylr1d_description::kCameras[1].image_hz, ylr1d_description::kCameraFrames[1]},
  {"Left Depth Info",      ylr1d_description::kCameras[1].depth_info,  SensorKind::CameraInfo,  ylr1d_description::kCameras[1].image_hz, ylr1d_description::kCameraFrames[1]},
  {"Left Depth Cloud",     ylr1d_description::kCameras[1].depth_cloud, SensorKind::PointCloud2, ylr1d_description::kCameras[1].image_hz, ylr1d_description::kCameraFrames[1]},
  {"Left IR",              ylr1d_description::kCameras[1].ir,          SensorKind::Image,       ylr1d_description::kCameras[1].ir_hz, ylr1d_description::kCameraFrames[1]},
  {"Left IR Info",         ylr1d_description::kCameras[1].ir_info,     SensorKind::CameraInfo,  ylr1d_description::kCameras[1].ir_hz, ylr1d_description::kCameraFrames[1]},
  // right 相机
  {"Right RGB",            ylr1d_description::kCameras[2].rgb,         SensorKind::Image,       ylr1d_description::kCameras[2].image_hz, ylr1d_description::kCameraFrames[2]},
  {"Right RGB Info",       ylr1d_description::kCameras[2].rgb_info,    SensorKind::CameraInfo,  ylr1d_description::kCameras[2].image_hz, ylr1d_description::kCameraFrames[2]},
  {"Right Depth",          ylr1d_description::kCameras[2].depth,       SensorKind::Image,       ylr1d_description::kCameras[2].image_hz, ylr1d_description::kCameraFrames[2]},
  {"Right Depth Info",     ylr1d_description::kCameras[2].depth_info,  SensorKind::CameraInfo,  ylr1d_description::kCameras[2].image_hz, ylr1d_description::kCameraFrames[2]},
  {"Right Depth Cloud",    ylr1d_description::kCameras[2].depth_cloud, SensorKind::PointCloud2, ylr1d_description::kCameras[2].image_hz, ylr1d_description::kCameraFrames[2]},
  {"Right IR",             ylr1d_description::kCameras[2].ir,          SensorKind::Image,       ylr1d_description::kCameras[2].ir_hz, ylr1d_description::kCameraFrames[2]},
  {"Right IR Info",        ylr1d_description::kCameras[2].ir_info,     SensorKind::CameraInfo,  ylr1d_description::kCameras[2].ir_hz, ylr1d_description::kCameraFrames[2]},
  // 雷达
  {"Radar",                ylr1d_description::kRadarTopic,             SensorKind::LaserScan,   ylr1d_description::kRadarHz, ylr1d_description::kRadarFrame},
  // 超声（4 路，话题名带 /range，消息类型为 LaserScan）
  {"Ultrasonic LF",        ylr1d_description::kSonarTopics[0],         SensorKind::LaserScan,   ylr1d_description::kSonarHz, ylr1d_description::kSonarFrames[0]},
  {"Ultrasonic RF",        ylr1d_description::kSonarTopics[1],         SensorKind::LaserScan,   ylr1d_description::kSonarHz, ylr1d_description::kSonarFrames[1]},
  {"Ultrasonic LB",        ylr1d_description::kSonarTopics[2],         SensorKind::LaserScan,   ylr1d_description::kSonarHz, ylr1d_description::kSonarFrames[2]},
  {"Ultrasonic RB",        ylr1d_description::kSonarTopics[3],         SensorKind::LaserScan,   ylr1d_description::kSonarHz, ylr1d_description::kSonarFrames[3]},
  // IMU
  {"IMU",                  ylr1d_description::kImuTopic,               SensorKind::Imu,         ylr1d_description::kImuHz, ylr1d_description::kImuFrame},
};
inline constexpr std::size_t kSensorSpecCount =
    sizeof(kSensorSpecs) / sizeof(kSensorSpecs[0]);

/// 按 SensorKind 收集 kSensorSpecs 中属于该类型的规格列表（一节点一种消息类型，
/// 该类型下所有 topic 由同一处理函数处理）。接收节点与分发层 sensor_dispatch 共用。
inline std::vector<const SensorTopicSpec *> specsForKind(SensorKind kind) {
  std::vector<const SensorTopicSpec *> out;
  out.reserve(kSensorSpecCount);
  for (const auto & s : kSensorSpecs) {
    if (s.kind == kind) out.push_back(&s);
  }
  return out;
}

}  // namespace ylr1d_perception

#endif  // YLR1D_PERCEPTION__CONFIG__SENSOR_TOPICS_HPP_
