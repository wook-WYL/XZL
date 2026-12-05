#include "ylr1d_perception/receive/joint_state_receiver.hpp"
#include "ylr1d_description/config/joint_config.hpp"

#include <algorithm>

namespace ylr1d_perception {

namespace {

/// 上游 /joint_states 断流判定门限：100Hz 数据源，1s 无新帧视为停发。
constexpr auto kStaleTimeout = std::chrono::seconds(1);

/// 接收层全量干净关节状态输出话题（内部前缀；对外
/// /perception/sensors/joint_states 由分发层 sensor_dispatch 发布）。
inline constexpr const char * kCleanJointStatesTopic = "/perception_self/sensors/joint_states";

}  // namespace

JointStateReceiver::JointStateReceiver(const rclcpp::NodeOptions & options)
  : Node("joint_state_receiver", options)
{
  sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) { callback(msg); });

  pub_ = create_publisher<sensor_msgs::msg::JointState>(kCleanJointStatesTopic, 10);

  // 周期检查上游停发（上游断则本节点透传也会静默停发，下游无感）。
  timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() { check_stale(); });

  RCLCPP_INFO(get_logger(), "Joint state receiver started (NaN -> 0.0) -> %s",
              kCleanJointStatesTopic);
}

void JointStateReceiver::callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // name/position/velocity 必须等长，否则下游按 name[i] 取 position[i] 越界。
  if (!(msg->name.size() == msg->position.size() &&
        msg->name.size() == msg->velocity.size() &&
        msg->name.size() == msg->effort.size())) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "malformed /joint_states (name=%zu position=%zu velocity=%zu effort=%zu), skip frame",
                         msg->name.size(), msg->position.size(),
                         msg->velocity.size(), msg->effort.size());
    return;
  }

  // 关键关节名完整性（B2-R2）：30 关节全名必须齐全。下游 estimator / wheel_odometry 按名
  // 查找，缺名会被当作 0 → 反馈跳变；等长校验不查"名齐全"，此处丢帧 + 告警兜底。
  {
    const auto & names = msg->name;
    auto has = [&names](const char * n) {
      return std::find(names.begin(), names.end(), n) != names.end(); };
    bool missing = false;
    for (const auto * n : ylr1d_description::kSteeringJoints) if (!has(n)) missing = true;
    for (const auto * n : ylr1d_description::kWheelJoints)   if (!has(n)) missing = true;
    for (const auto * n : ylr1d_description::kTorsoJoints)   if (!has(n)) missing = true;
    for (const auto * n : ylr1d_description::kLeftArmJoints) if (!has(n)) missing = true;
    for (const auto * n : ylr1d_description::kRightArmJoints) if (!has(n)) missing = true;
    if (missing) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "incomplete /joint_states joint names (30 required), skip frame");
      return;
    }
  }

  last_ts_ = std::chrono::steady_clock::now();
  have_first_ = true;

  auto out = sensor_msgs::msg::JointState();
  out.header = msg->header;
  out.name = msg->name;
  out.position.resize(msg->position.size());
  out.velocity.resize(msg->velocity.size());
  out.effort.resize(msg->effort.size());

  for (std::size_t i = 0; i < msg->position.size(); ++i) {
    out.position[i] = std::isnan(msg->position[i]) ? 0.0 : msg->position[i];
  }
  for (std::size_t i = 0; i < msg->velocity.size(); ++i) {
    out.velocity[i] = std::isnan(msg->velocity[i]) ? 0.0 : msg->velocity[i];
  }
  for (std::size_t i = 0; i < msg->effort.size(); ++i) {
    out.effort[i] = std::isnan(msg->effort[i]) ? 0.0 : msg->effort[i];
  }

  pub_->publish(out);
}

void JointStateReceiver::check_stale()
{
  if (!have_first_) return;
  if (std::chrono::steady_clock::now() - last_ts_ > kStaleTimeout) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "upstream /joint_states stale (>1s), not forwarding");
  }
}

}  // namespace ylr1d_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ylr1d_perception::JointStateReceiver>());
  rclcpp::shutdown();
  return 0;
}
