#ifndef YLR1D_HMI__CONFIG__SENSOR_TOPICS_HPP_
#define YLR1D_HMI__CONFIG__SENSOR_TOPICS_HPP_

// 传感器话题 HMI 视图：相机分组 + 监视用 SensorSpec；
// 话题字符串单一来源 ylr1d_description（sensor_topics.hpp），此处仅组织 HMI 结构。

#include "ylr1d_description/config/sensor_topics.hpp"

namespace ylr1d_hmi {

/// One robot camera unit: RGB / depth / IR streams plus their camera_info.
/// 话题字符串与帧率单一来源 ylr1d_description（sensor_topics.hpp），此处只保留 HMI 视图结构。
struct CameraSpec {
  const char * name;
  const char * rgb, * depth, * ir;
  const char * rgb_info, * depth_info, * ir_info;
  int update_rate;
};

inline constexpr CameraSpec kCameras[3] = {
  {"Global",
   ylr1d_description::kCameras[0].rgb,        ylr1d_description::kCameras[0].depth,        ylr1d_description::kCameras[0].ir,
   ylr1d_description::kCameras[0].rgb_info,   ylr1d_description::kCameras[0].depth_info,   ylr1d_description::kCameras[0].ir_info,
   static_cast<int>(ylr1d_description::kCameras[0].image_hz)},
  {"Left",
   ylr1d_description::kCameras[1].rgb,        ylr1d_description::kCameras[1].depth,        ylr1d_description::kCameras[1].ir,
   ylr1d_description::kCameras[1].rgb_info,   ylr1d_description::kCameras[1].depth_info,   ylr1d_description::kCameras[1].ir_info,
   static_cast<int>(ylr1d_description::kCameras[1].image_hz)},
  {"Right",
   ylr1d_description::kCameras[2].rgb,        ylr1d_description::kCameras[2].depth,        ylr1d_description::kCameras[2].ir,
   ylr1d_description::kCameras[2].rgb_info,   ylr1d_description::kCameras[2].depth_info,   ylr1d_description::kCameras[2].ir_info,
   static_cast<int>(ylr1d_description::kCameras[2].image_hz)},
};

/// Depth-camera point clouds — one per camera.
inline constexpr const char * kCloudTopics[3] = {
  ylr1d_description::kCameras[0].depth_cloud,
  ylr1d_description::kCameras[1].depth_cloud,
  ylr1d_description::kCameras[2].depth_cloud,
};

inline constexpr const char * kRadarTopic = ylr1d_description::kRadarTopic;

/// Short display names for the four ultrasonic units (LF / RF / LB / RB).
inline constexpr const char * kSonarNames[4] = {"LF", "RF", "LB", "RB"};

inline constexpr const char * kSonarTopics[4] = {
  ylr1d_description::kSonarTopics[0],
  ylr1d_description::kSonarTopics[1],
  ylr1d_description::kSonarTopics[2],
  ylr1d_description::kSonarTopics[3],
};

inline constexpr const char * kImuTopic = ylr1d_description::kImuTopic;

/// Flat liveness table used by the monitor's Sensors tab. Topic strings point
/// at the atomic tables above so there is exactly one source of truth.
struct SensorSpec {
  const char * label;
  const char * topic;
  int kind;  // 0=Image, 1=PointCloud2, 2=LaserScan, 3=IMU
};

inline const SensorSpec kSensorSpecs[] = {
  {"Global Cam RGB",   kCameras[0].rgb,   0},
  {"Global Cam Depth", kCameras[0].depth, 0},
  {"Global Cam IR",    kCameras[0].ir,    0},
  {"Left Cam RGB",     kCameras[1].rgb,   0},
  {"Left Cam Depth",   kCameras[1].depth, 0},
  {"Left Cam IR",      kCameras[1].ir,    0},
  {"Right Cam RGB",    kCameras[2].rgb,   0},
  {"Right Cam Depth",  kCameras[2].depth, 0},
  {"Right Cam IR",     kCameras[2].ir,    0},
  {"Global Cloud",     kCloudTopics[0],   1},
  {"Left Cloud",       kCloudTopics[1],   1},
  {"Right Cloud",      kCloudTopics[2],   1},
  {"Radar",            kRadarTopic,       2},
  {"Ultrasonic LF",    kSonarTopics[0],   2},
  {"Ultrasonic RF",    kSonarTopics[1],   2},
  {"Ultrasonic LB",    kSonarTopics[2],   2},
  {"Ultrasonic RB",    kSonarTopics[3],   2},
  {"IMU",              kImuTopic,         3},
};

}  // namespace ylr1d_hmi

#endif  // YLR1D_HMI__CONFIG__SENSOR_TOPICS_HPP_
