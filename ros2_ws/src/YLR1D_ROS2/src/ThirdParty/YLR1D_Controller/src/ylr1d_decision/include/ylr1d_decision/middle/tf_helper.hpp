// ylr1d_decision 中层 —— TF 辅助（"融合信息"：读当前位姿 / 末端位姿）
#pragma once

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>

#include <string>

namespace ylr1d_decision {

struct TfHelper {
  explicit TfHelper(tf2_ros::Buffer * buf) : buf_(buf) {}

  // map -> Link_Base：当前底座位姿（x / y / yaw），失败返回 false
  bool lookupBasePose(double & x, double & y, double & yaw) const {
    geometry_msgs::msg::TransformStamped tf;
    if (!lookup("map", "Link_Base", tf)) return false;
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    tf2::Quaternion q(tf.transform.rotation.x, tf.transform.rotation.y,
                      tf.transform.rotation.z, tf.transform.rotation.w);
    double r = 0.0, p = 0.0;
    tf2::Matrix3x3(q).getRPY(r, p, yaw);
    return true;
  }

  // map 系点 -> Link_Base 系（世界坐标输入（瞄准点等）转基座系）
  bool lookupPointInBase(double x, double y, double z, double & bx, double & by,
                         double & bz) const {
    geometry_msgs::msg::TransformStamped tf;
    if (!lookup("map", "Link_Base", tf)) return false;
    const auto & t = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    tf2::Quaternion qu(q.x, q.y, q.z, q.w);
    const tf2::Vector3 p(x, y, z);
    const tf2::Vector3 pb = tf2::quatRotate(qu.inverse(), p - tf2::Vector3(t.x, t.y, t.z));
    bx = pb.x(); by = pb.y(); bz = pb.z();
    return true;
  }

  // Link_Base -> 末端（part=1 左臂 Link_LeftArm7 / part=2 右臂 Link_RightArm7）
  bool lookupEePose(int part, geometry_msgs::msg::Pose & out) const {
    const std::string frame = (part == 1) ? "Link_LeftArm7" : "Link_RightArm7";
    geometry_msgs::msg::TransformStamped tf;
    if (!lookup("Link_Base", frame, tf)) return false;
    out.position.x = tf.transform.translation.x;
    out.position.y = tf.transform.translation.y;
    out.position.z = tf.transform.translation.z;
    out.orientation = tf.transform.rotation;
    return true;
  }

private:
  bool lookup(const std::string & target, const std::string & source,
              geometry_msgs::msg::TransformStamped & out) const {
    try {
      out = buf_->lookupTransform(target, source, tf2::TimePointZero,
                                  tf2::durationFromSec(3.0));
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }
  tf2_ros::Buffer * buf_;
};

}  // namespace ylr1d_decision