// 物理层仿真组件实现（声明见 plant_sim_component.hpp）。
#include "ylr1d_plant/sim/plant_sim_component.hpp"

#include "ylr1d_plant/config/command_topics.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <cmath>
#include <stdexcept>

namespace ylr1d_plant {

namespace {

/// 加速度命令（/plant/<组>/cmd）的新鲜度门限。超过该时长未收到新 cmd 即视为
/// 上游断流 → 急停（位置组保持位置 / wheels 速度归零）。0.5s ≈ 50 个 100Hz 周期。
constexpr auto kStaleTimeout = std::chrono::milliseconds(500);

/// 主循环频率：与控制层/算法层一致（100Hz），dt 固定。
constexpr double kLoopHz = 100.0;

/// 从 JointState 按关节名取 position（is_position=true）或 velocity 字段之一。
/// 找到返回 true 并写出值；消息中不含该关节名时返回 false。
bool try_sample(const sensor_msgs::msg::JointState & msg, const std::string & name,
                bool is_position, double & out) {
  const auto & vec = is_position ? msg.position : msg.velocity;
  for (size_t i = 0; i < msg.name.size() && i < vec.size(); ++i) {
    if (msg.name[i] == name) {
      out = std::isnan(vec[i]) ? 0.0 : vec[i];
      return true;
    }
  }
  return false;
}

}  // namespace

PlantSim::PlantSim(const rclcpp::NodeOptions & options)
    : Node("plant_sim", options) {
  // 5 组定义（steering/wheels/torso/left_arm/right_arm）与命令话题（发布方自持常量）。
  struct GroupSpec {
    const char * name;
    const char * cmd_topic;
  };
  constexpr GroupSpec kSpecs[5] = {
      {"steering",   kSteeringTopic},
      {"wheels",     kWheelTopic},
      {"torso",      kTorsoTopic},
      {"left_arm",   kLeftArmTopic},
      {"right_arm",  kRightArmTopic},
  };
  for (std::size_t g = 0; g < 5; ++g) {
    const auto * def = ylr1d_description::jointGroupFor(kSpecs[g].name);
    if (!def) {
      RCLCPP_FATAL(get_logger(), "invalid group '%s'", kSpecs[g].name);
      throw std::runtime_error("invalid plant group");
    }
    groups_[g].def = def;
    groups_[g].cmd_topic = kSpecs[g].cmd_topic;
    groups_[g].accel.assign(def->count, 0.0);
    // 限幅取自 ylr1d_description/config/joint_config.hpp（全局单一来源），按组类型区分位置/速度型。
    std::vector<ylr1d_description::JointLimit> limits;
    for (std::size_t i = 0; i < def->count; ++i) {
      limits.push_back(ylr1d_description::jointLimitFor(def->joints[i]));
    }
    groups_[g].plant.configure(limits, def->is_position);

    accel_subs_[g] = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/plant/" + std::string(kSpecs[g].name) + "/cmd", 10,
        [this, g](const std_msgs::msg::Float64MultiArray::SharedPtr msg) { on_accel(g, *msg); });
    cmd_pubs_[g] = create_publisher<std_msgs::msg::Float64MultiArray>(
        kSpecs[g].cmd_topic, 10);
  }
  // 初始化源：/perception/sensors/joint_states（感知层 joint_state_receiver 清洗后的全量关节状态）。
  joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/perception/sensors/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_states(*msg); });

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / kLoopHz),
                             [this]() { timer_cb(); });

  // 健康话题：报告各组初始化/断流状态（供 monitor 展示，与控制层 health 同风格）。
  health_pub_ = create_publisher<std_msgs::msg::String>("/health/" + std::string(get_name()), 10);
  health_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                    [this]() { publish_health(); });

  RCLCPP_INFO(get_logger(), "plant_sim started (%.0f Hz, 5 groups, accel->position)",
              kLoopHz);
}

void PlantSim::on_accel(std::size_t g, const std_msgs::msg::Float64MultiArray & msg) {
  auto & grp = groups_[g];
  // 采样保持：尺寸对齐组维数（短补 0、长截断），非有限值清洗为 0
  // （NaN/Inf 会穿透 SimPlant 的 std::clamp 污染下发命令，P1-6）。
  const size_t n = std::min(msg.data.size(), grp.def->count);
  for (size_t i = 0; i < grp.def->count; ++i) {
    const double v = i < n ? msg.data[i] : 0.0;
    grp.accel[i] = std::isfinite(v) ? v : 0.0;
  }
  grp.have_accel = true;
  grp.last_accel_ts = std::chrono::steady_clock::now();
}

void PlantSim::on_joint_states(const sensor_msgs::msg::JointState & msg) {
  // 初始化源：/perception/sensors/joint_states（感知层 joint_state_receiver 清洗后数据）。
  // 逐组取该组首帧真实位置初始化 plant（只初始化一次 = Gazebo 首帧位置），避免从 0 起步的命令跳变。
  for (std::size_t g = 0; g < groups_.size(); ++g) {
    auto & grp = groups_[g];
    if (grp.plant.initialized()) continue;
    Eigen::VectorXd init(static_cast<Eigen::Index>(grp.def->count));
    bool any = false;
    for (std::size_t i = 0; i < grp.def->count; ++i) {
      double v = 0.0;
      if (try_sample(msg, grp.def->joints[i], grp.def->is_position, v)) {
        init[static_cast<Eigen::Index>(i)] = v;
        any = true;
      }
    }
    if (!any) continue;
    grp.plant.initialize(init);
    RCLCPP_INFO(get_logger(), "%s plant initialized from /perception/sensors/joint_states",
                grp.def->name);
  }
}

void PlantSim::timer_cb() {
  const double dt = 1.0 / kLoopHz;
  for (std::size_t g = 0; g < groups_.size(); ++g) {
    auto & grp = groups_[g];
    // 未初始化（未收到 Gazebo 反馈）：不发命令，Gazebo 保持 spawn 姿态。
    if (!grp.plant.initialized()) continue;

    const bool fresh = grp.have_accel &&
        (std::chrono::steady_clock::now() - grp.last_accel_ts <= kStaleTimeout);
    // E_STOP 状态沿日志：只打迁移沿（fresh→急停 / 急停→恢复），不打 100Hz 周期。
    if (!fresh && grp.have_accel && !grp.prev_estop) {
      grp.prev_estop = true;
      RCLCPP_WARN(get_logger(), "E_STOP: %s (last cmd %.1fs ago)",
                  grp.def->name,
                  std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - grp.last_accel_ts).count());
    } else if (fresh && grp.prev_estop) {
      grp.prev_estop = false;
      RCLCPP_INFO(get_logger(), "%s e-stop cleared, resuming", grp.def->name);
    }

    if (fresh) {
      Eigen::VectorXd u(static_cast<Eigen::Index>(grp.def->count));
      for (std::size_t i = 0; i < grp.def->count; ++i) {
        u[static_cast<Eigen::Index>(i)] = grp.accel[i];
      }
      grp.plant.simulate(u, dt);  // 积分推进
    }

    // 下发命令：正常 = 积分后主状态；断流急停 = 位置组保持当前位置 / wheels 速度归零。
    auto cmd = std_msgs::msg::Float64MultiArray();
    if (fresh) {
      const Eigen::VectorXd & s = grp.plant.state();
      for (Eigen::Index i = 0; i < s.size(); ++i) {
        cmd.data.push_back(s[static_cast<Eigen::Index>(i)]);
      }
    } else if (grp.def->is_position) {
      const Eigen::VectorXd & s = grp.plant.state();  // 保持位置（不积分）
      for (Eigen::Index i = 0; i < s.size(); ++i) {
        cmd.data.push_back(s[static_cast<Eigen::Index>(i)]);
      }
    } else {
      cmd.data.assign(grp.def->count, 0.0);  // wheels 速度归零
    }
    // 物理层命令无人订阅时不发（下游未就绪，避免空转刷话题）；已初始化且有加速度
    // 却无订阅 → 节流告警（对照控制层 C3 风格）。
    if (!cmd_has_subscribers(g)) {
      if (grp.plant.initialized() && grp.have_accel) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "%s commands not subscribed (skip output)", grp.def->name);
      }
    } else {
      cmd_pubs_[g]->publish(cmd);
    }
  }
}

void PlantSim::publish_health() {
  // 结构化状态（B2-R4，三态对齐控制层语义，见 CLAUDE.md 陷阱 18）：
  //   AWAITING_FEEDBACK  —— 未收到初始化测量（感知层未并入）
  //   AWAITING_ACCEL     —— 已初始化但从未收到控制层加速度（控制层未起，非异常）
  //   E_STOP:<组>        —— 曾收到加速度后断流（急停生效）
  //   OK                 —— 全部组正常下发
  std::string awaiting_accel, estop;
  bool all_initialized = true;
  for (auto & grp : groups_) {
    if (!grp.plant.initialized()) { all_initialized = false; continue; }
    const bool fresh = grp.have_accel &&
        (std::chrono::steady_clock::now() - grp.last_accel_ts <= kStaleTimeout);
    if (fresh) continue;
    if (!grp.have_accel) {           // 从未收到 cmd → 等待（与控制层 AWAITING_ACCEL 同义）
      if (!awaiting_accel.empty()) awaiting_accel += ",";
      awaiting_accel += grp.def->name;
    } else {                          // 曾收到后断流 → 急停
      if (!estop.empty()) estop += ",";
      estop += grp.def->name;
    }
  }
  if (!all_initialized) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "plant not initialized: waiting /perception/sensors/joint_states");
  } else if (!awaiting_accel.empty() && estop.empty()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                         "waiting accel from control layer: %s", awaiting_accel.c_str());
  }
  std_msgs::msg::String msg;
  if (!estop.empty()) {
    msg.data = "E_STOP:" + estop;
  } else if (!awaiting_accel.empty()) {
    msg.data = "AWAITING_ACCEL:" + awaiting_accel;
  } else {
    msg.data = all_initialized ? "OK" : "AWAITING_FEEDBACK";
  }
  health_pub_->publish(msg);
}

}  // namespace ylr1d_plant

RCLCPP_COMPONENTS_REGISTER_NODE(ylr1d_plant::PlantSim)
