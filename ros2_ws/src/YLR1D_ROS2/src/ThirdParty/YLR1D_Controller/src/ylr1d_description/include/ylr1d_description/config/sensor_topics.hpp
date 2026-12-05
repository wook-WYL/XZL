#ifndef YLR1D_DESCRIPTION__CONFIG__SENSOR_TOPICS_HPP_
#define YLR1D_DESCRIPTION__CONFIG__SENSOR_TOPICS_HPP_

#include <cstddef>

namespace ylr1d_description {

// ── 传感器话题单一来源（从感知层/HMI 两处收敛）────────────────
// 全部 Gazebo 传感器话题字符串只在此定义。感知层 kSensorSpecs（27 路 flat 表）与
// HMI kCameras/kSensorSpecs（相机分组 + 监视表）均引用本文件，禁止在其它文件重复
// 写话题名。数值基准：本包 `urdf/ylr1d_sensor_vis.xacro` 与 `config/sensors.yaml`。

/// 单相机话题组：3 相机 ×（rgb/depth/ir 的 image_raw + camera_info + depth/points）。
struct CameraTopics {
  const char * name;                            // 显示名（Global / Left / Right）
  const char * rgb, * depth, * ir;              // image_raw 话题
  const char * rgb_info, * depth_info, * ir_info;  // camera_info 话题
  const char * depth_cloud;                     // depth/points 话题
  double image_hz;                              // 图像 / camera_info / 点云帧率
  double ir_hz;                                 // 红外流帧率
};

inline constexpr CameraTopics kCameras[3] = {
  {"Global",
   "/global_camera/rgb/image_raw",        "/global_camera/depth/image_raw",        "/global_camera/infrared/image_raw",
   "/global_camera/rgb/camera_info",      "/global_camera/depth/camera_info",      "/global_camera/infrared/camera_info",
   "/global_camera/depth/points", 30.0, 15.0},
  {"Left",
   "/left_camera/rgb/image_raw",          "/left_camera/depth/image_raw",          "/left_camera/infrared/image_raw",
   "/left_camera/rgb/camera_info",        "/left_camera/depth/camera_info",        "/left_camera/infrared/camera_info",
   "/left_camera/depth/points", 30.0, 15.0},
  {"Right",
   "/right_camera/rgb/image_raw",         "/right_camera/depth/image_raw",         "/right_camera/infrared/image_raw",
   "/right_camera/rgb/camera_info",       "/right_camera/depth/camera_info",       "/right_camera/infrared/camera_info",
   "/right_camera/depth/points", 30.0, 15.0},
};
inline constexpr std::size_t kCameraCount = 3;

inline constexpr const char * kRadarTopic = "/radar/scan";
inline constexpr double kRadarHz = 12.0;

/// 4 路超声（LF / RF / LB / RB）。话题名带 /range 后缀，消息类型为 LaserScan（见感知层表）。
inline constexpr const char * kSonarTopics[4] = {
  "/lf_ultrasonic/range", "/rf_ultrasonic/range",
  "/lb_ultrasonic/range", "/rb_ultrasonic/range"};
inline constexpr std::size_t kSonarCount = 4;
inline constexpr double kSonarHz = 20.0;

inline constexpr const char * kImuTopic = "/imu_data";
inline constexpr double kImuHz = 116.0;

// ── 传感器 TF 静态帧（xacro link 名，2026-08-16 感知层 frame 修正用）──────────
// 背景：gazebo_ros 插件的 <frame_name> 在本机未生效，Gazebo 输出的 header.frame_id
// 均为父链 Link_Base；感知层接收节点按本表把转发的 frame 修正为传感器真实 frame
// （TF 静态帧均存在，见 /tf_static）。顺序与 kCameras / kSonarTopics 一致。
inline constexpr const char * kCameraFrames[3] = {
  "Link_GlobalCameraSensor", "Link_LeftCameraSensor", "Link_RightCameraSensor"};
inline constexpr const char * kRadarFrame = "Link_RadarSensor";
inline constexpr const char * kSonarFrames[4] = {
  "Link_LFUltrasonicSensor", "Link_RFUltrasonicSensor",
  "Link_LBUltrasonicSensor", "Link_RBUltrasonicSensor"};
inline constexpr const char * kImuFrame = "Link_IMUSensor";

}  // namespace ylr1d_description

#endif  // YLR1D_DESCRIPTION__CONFIG__SENSOR_TOPICS_HPP_
