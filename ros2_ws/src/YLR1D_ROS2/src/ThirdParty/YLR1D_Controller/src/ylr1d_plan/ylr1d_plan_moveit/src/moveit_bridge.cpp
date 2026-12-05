#include "ylr1d_plan_moveit/moveit_bridge.hpp"

namespace ylr1d_plan_moveit {

MoveItBridge::MoveItBridge(const rclcpp::NodeOptions & options)
  : Node("moveit_bridge", options),
    discretizer_(std::make_unique<StepDiscretizer>())
{
}

void MoveItBridge::init() {
  // 服务 API 版无需后置初始化（不创建 MoveGroupInterface）。

  // move_group 服务 + 转译层 action client
  ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("compute_ik");
  plan_client_ = create_client<moveit_msgs::srv::GetMotionPlan>("plan_kinematic_path");
  arm_client_ = rclcpp_action::create_client<ArmMove>(this, "arm_move");
  gripper_client_ = rclcpp_action::create_client<GripperMove>(this, "gripper_move");
  result_pub_ = create_publisher<PlanMoveResult>("plan/moveit/result", 10);

  // start state 单一来源：感知层清洗后的 /perception/sensors/joint_states（NaN→0，
  // 棱柱关节 torso 恰为 NaN 高发关节；不用原始 /joint_states）。
  js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "perception/sensors/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr m) {
        std::lock_guard<std::mutex> lk(js_mutex_);
        latest_js_ = m;
      });

  // 新接口（/plan/moveit/ 前缀，P4 带 part）
  goal_sub_ = create_subscription<MoveItGoal>(
      "plan/moveit/moveit_goal", 10,
      [this](const MoveItGoal::SharedPtr m) { onGoal(m); });
  gripper_goal_sub_ = create_subscription<GripperGoal>(
      "plan/moveit/gripper_goal", 10,
      [this](const GripperGoal::SharedPtr m) { onGripperGoal(m); });
  // 内部控制通道（2026-08-20）：cancel 由 bridge 消费；set_aim_distance 由
  // moveit_goal_server（wrapper）消费，bridge 不关心。
  control_sub_ = create_subscription<MoveItControl>(
      "plan/moveit/control", 10,
      [this](const MoveItControl::SharedPtr m) { onControl(m); });

  // 规划看门狗：move_group 服务挂起（无响应）时兜底，避免 processing_ 永久占位。
  watchdog_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {
    if (planning_inflight_ &&
        std::chrono::steady_clock::now() - planning_start_ > std::chrono::seconds(20)) {
      planning_inflight_ = false;
      RCLCPP_ERROR(get_logger(), "planning timeout (>20s), aborting goal");
      auto done = planning_done_;
      planning_done_ = nullptr;
      if (done) done(false);
    }
  });

  RCLCPP_INFO(get_logger(),
              "moveit_bridge ready: /plan/moveit/{moveit_goal,gripper_goal,control,result} "
              "-> /compute_ik + /plan_kinematic_path -> arm_move/gripper_move");
}

// ── part 路由 ──────────────────────────────────────────────────
std::string MoveItBridge::groupForPart(int8_t part) const {
  switch (part) {
    case kPartTorso:    return "torso";
    case kPartLeftArm:  return "left_arm";
    case kPartRightArm: return "right_arm";
    default: return "";
  }
}

// ── 结果 / 中止 ───────────────────────────────────────────────
void MoveItBridge::publish_result(int8_t kind, int8_t part, bool ok, const std::string & detail) {
  PlanMoveResult r;
  r.kind = kind;
  r.success = ok;
  r.message = detail;
  result_pub_->publish(r);
  const char * who = (kind == kResultKindGripper) ? "gripper" : "moveit_goal";
  if (ok) {
    RCLCPP_INFO(get_logger(), "%s part=%d 成功 (%s)", who, static_cast<int>(part),
                detail.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "%s part=%d 失败 (%s)", who, static_cast<int>(part),
                detail.c_str());
  }
}

void MoveItBridge::abort_chain(const std::string & reason) {
  processing_ = false;
  waypoints_.clear();
  waypoint_idx_ = 0;
  publish_result(kResultKindArm, current_part_, false, reason);
}

// ── 控制通道（/plan/moveit/control）──────────────────────────
void MoveItBridge::onControl(const MoveItControl::SharedPtr msg) {
  if (msg->command == "cancel") {
    RCLCPP_INFO(get_logger(), "收到 cancel（%s），中止当前目标", msg->reason.c_str());
    ++chain_id_;              // 使所有在途回调（IK/plan/waypoint/夹爪）失配丢弃
    if (processing_) {
      abort_chain("canceled by client");
    }
    // 在途夹爪 goal 一并取消（active_gripper_goal_ 持有）
    if (active_gripper_goal_ && gripper_client_->action_server_is_ready()) {
      gripper_client_->async_cancel_goal(active_gripper_goal_);
      active_gripper_goal_.reset();
    }
  }
  // set_aim_distance 由 moveit_goal_server 消费（wrapper），bridge 不处理。
}

// ── 目标回调（/plan/moveit/*）────────────────────────────────
void MoveItBridge::onGoal(const MoveItGoal::SharedPtr msg) {
  if (processing_) {
    RCLCPP_WARN(get_logger(), "正在处理上一条目标（在途标志），忽略新目标");
    return;
  }
  const std::string group = groupForPart(msg->part);
  if (group.empty()) {
    RCLCPP_WARN(get_logger(), "未知 part=%d（0=躯干 1=左臂 2=右臂）", static_cast<int>(msg->part));
    return;
  }
  // P0-5：joint_positions 数量与规划组关节数不一致 → 拒绝（缺约束关节会自由规划到意外位形）。
  const size_t expected = kGroupJoints().at(group).size();
  if (!msg->joint_positions.empty() && msg->joint_positions.size() != expected) {
    RCLCPP_WARN(get_logger(), "joint_positions size %zu != group %s joints %zu, reject",
                msg->joint_positions.size(), group.c_str(), expected);
    publish_result(kResultKindArm, msg->part, false, "joint_positions size mismatch");
    return;
  }
  if (!arm_client_->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_WARN(get_logger(), "arm_move action server 不可用（转译层未起？）");
    return;
  }
  const uint64_t cid = ++chain_id_;
  current_part_ = msg->part;
  goal_group_ = group;
  processing_ = true;
  auto on_done = [this, cid](bool ok) {
    if (cid != chain_id_) return;  // 已被取消/替换：结果属于旧链
    // 失败：释放在途 + 发失败结果；成功由 waypoint 链完成时发布（result 语义 = 执行完成）。
    if (!ok) {
      processing_ = false;
      publish_result(kResultKindArm, current_part_, false, "planning/execution failed");
    }
  };
  if (!msg->joint_positions.empty()) {
    planToJointsAsync(group, msg->joint_positions, cid, on_done);   // 躯干/关节目标
  } else {
    planToPoseAsync(group, msg->pose, cid, on_done);                // 末端位姿（统一 Link_Base 系）
  }
}

void MoveItBridge::onGripperGoal(const GripperGoal::SharedPtr msg) {
  if (!gripper_client_->wait_for_action_server(std::chrono::seconds(1))) {
    RCLCPP_WARN(get_logger(), "gripper_move action server 不可用（转译层未起？）");
    return;
  }
  const uint64_t cid = ++chain_id_;
  sendGripper(msg->part, msg->open, cid);
}


// ── 规划（全异步：IK/plan 服务响应由主 spin 处理回调推进，绝不阻塞回调线程；
//    避免 MoveGroupInterface 多实例 executor 冲突 + wait_for/spin_until 死锁）──
void MoveItBridge::planToPoseAsync(const std::string & group,
                                   const geometry_msgs::msg::PoseStamped & pose,
                                   uint64_t cid, std::function<void(bool)> on_done) {
  RCLCPP_INFO(get_logger(), "planToPose: group=%s goal_frame=%s",
              group.c_str(), pose.header.frame_id.c_str());
  {  // 服务等待加重试（最长 ~180s）：move_group 在 WSL 下初始化慢，HMI 随时发目标也能等到
    bool svc = false;
    for (int i = 0; i < 36 && !svc; ++i) {
      svc = ik_client_->wait_for_service(std::chrono::seconds(5));
      if (!svc) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "/compute_ik 服务不可用（move_group 未就绪？），重试中...");
      }
    }
    if (!svc) { on_done(false); return; }
  }
  auto ikreq = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
  ikreq->ik_request.group_name = group;
  ikreq->ik_request.pose_stamped = pose;
  ikreq->ik_request.avoid_collisions = true;
  ikreq->ik_request.timeout.sec = 5;
  planning_inflight_ = true;
  planning_start_ = std::chrono::steady_clock::now();
  planning_done_ = on_done;
  ik_client_->async_send_request(
      ikreq,
      [this, group, cid, on_done](rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedFuture fut) {
        planning_inflight_ = false;   // 看门狗/响应互斥：响应到达即视为已处理
        if (cid != chain_id_) return; // 已被取消/替换：丢弃旧链响应
        auto resp = fut.get();
        if (!resp || resp->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          RCLCPP_WARN(get_logger(), "IK 失败 code=%d",
                      resp ? static_cast<int>(resp->error_code.val) : -1);
          on_done(false); return;
        }
        // 按规划组关节名提取 IK 解（solution 是全关节）
        std::map<std::string, double> sol;
        for (size_t i = 0; i < resp->solution.joint_state.name.size() &&
                            i < resp->solution.joint_state.position.size(); ++i) {
          sol[resp->solution.joint_state.name[i]] = resp->solution.joint_state.position[i];
        }
        std::vector<double> positions;
        for (const auto & j : kGroupJoints().at(group)) {
          auto it = sol.find(j);
          if (it == sol.end()) {
            RCLCPP_WARN(get_logger(), "IK 解缺关节 %s", j.c_str());
            on_done(false); return;
          }
          positions.push_back(it->second);
        }
        planToJointsAsync(group, positions, cid, on_done);
      });
}

void MoveItBridge::planToJointsAsync(const std::string & group,
                                     const std::vector<double> & positions,
                                     uint64_t cid, std::function<void(bool)> on_done) {
  {  // 服务等待加重试（最长 ~180s）：move_group 在 WSL 下初始化慢
    bool svc = false;
    for (int i = 0; i < 36 && !svc; ++i) {
      svc = plan_client_->wait_for_service(std::chrono::seconds(5));
      if (!svc) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                             "/plan_kinematic_path 服务不可用（move_group 未就绪？），重试中...");
      }
    }
    if (!svc) { on_done(false); return; }
  }
  auto req = std::make_shared<moveit_msgs::srv::GetMotionPlan::Request>();
  req->motion_plan_request.group_name = group;
  {
    std::lock_guard<std::mutex> lk(js_mutex_);
    if (!latest_js_) {
      RCLCPP_WARN(get_logger(), "尚无 /perception/sensors/joint_states（start state 缺失）");
      on_done(false); return;
    }
    req->motion_plan_request.start_state.joint_state = *latest_js_;
  }
  req->motion_plan_request.num_planning_attempts = 3;
  req->motion_plan_request.allowed_planning_time = 15.0;
  const auto & joints = kGroupJoints().at(group);
  moveit_msgs::msg::Constraints c;
  for (size_t i = 0; i < joints.size() && i < positions.size(); ++i) {
    moveit_msgs::msg::JointConstraint jc;
    jc.joint_name = joints[i];
    jc.position = positions[i];
    jc.tolerance_above = 0.02;
    jc.tolerance_below = 0.02;
    jc.weight = 1.0;
    c.joint_constraints.push_back(jc);
  }
  req->motion_plan_request.goal_constraints.push_back(c);
  planning_inflight_ = true;
  planning_start_ = std::chrono::steady_clock::now();
  planning_done_ = on_done;
  plan_client_->async_send_request(
      req,
      [this, cid, on_done](rclcpp::Client<moveit_msgs::srv::GetMotionPlan>::SharedFuture fut) {
        planning_inflight_ = false;   // 看门狗/响应互斥
        if (cid != chain_id_) return; // 已被取消/替换：丢弃旧链响应
        auto resp = fut.get();
        if (!resp || resp->motion_plan_response.error_code.val !=
                         moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          RCLCPP_WARN(get_logger(), "规划失败 code=%d",
                      resp ? static_cast<int>(resp->motion_plan_response.error_code.val) : -1);
          on_done(false); return;
        }
        RCLCPP_INFO(get_logger(), "规划成功，轨迹 %zu 点",
                    resp->motion_plan_response.trajectory.joint_trajectory.points.size());
        // 注意：这里不再 on_done(true)——result"成功"推迟到 waypoint 链执行完成（P0-5）。
        executeTrajectory(resp->motion_plan_response.trajectory, cid);
      });
}

// ── 执行 ───────────────────────────────────────────────────────
void MoveItBridge::executeTrajectory(const moveit_msgs::msg::RobotTrajectory & traj, uint64_t cid) {
  waypoints_ = discretizer_->discretize(traj);
  waypoint_idx_ = 0;
  RCLCPP_INFO(get_logger(), "离散为 %zu 个 waypoint，开始执行", waypoints_.size());
  sendNextWaypoint(cid);
}

void MoveItBridge::sendNextWaypoint(uint64_t cid) {
  if (waypoint_idx_ >= waypoints_.size()) {
    RCLCPP_INFO(get_logger(), "全部 waypoint 执行完毕");
    processing_ = false;       // 执行完成 → 可接受新目标
    // result 语义 = 执行完成；成功消息带 waypoint 数——0 个 = 目标与当前位形一致
    // （无动作，hmi/用户可见，避免"发啥都成功但没动"的错觉，2026-08-20 实跑）。
    const std::string detail = (waypoint_idx_ == 0)
        ? "no motion (start==goal, 0 waypoint)"
        : "all waypoints done (" + std::to_string(waypoint_idx_) + ")";
    publish_result(kResultKindArm, current_part_, true, detail);
    return;
  }
  sendWaypoint(waypoints_[waypoint_idx_], cid);
}

void MoveItBridge::sendWaypoint(const std::vector<double> & positions, uint64_t cid) {
  auto goal = ArmMove::Goal();
  goal.part = current_part_;   // 当前执行目标的 part（0=躯干 1=左臂 2=右臂）
  goal.positions = positions;

  auto send_opt = rclcpp_action::Client<ArmMove>::SendGoalOptions();
  send_opt.goal_response_callback =
      [this, cid](const ArmGoalHandle::SharedPtr & gh) {
        if (!gh) {
          // P0-5：goal 被拒时中止整条链（原实现只置死成员 waypoint_done_，链永久停滞）。
          if (cid != chain_id_) return;
          RCLCPP_WARN(get_logger(), "ArmMove goal 被拒绝，中止执行链");
          abort_chain("arm_move goal rejected");
        }
      };
  send_opt.result_callback =
      [this, cid](const ArmGoalHandle::WrappedResult & res) {
        if (cid != chain_id_) return;  // 已被取消/替换：结果属于旧链
        if (res.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "waypoint %zu/%zu 到位",
                      waypoint_idx_ + 1, waypoints_.size());
          ++waypoint_idx_;
          sendNextWaypoint(cid);
        } else {
          // P0-5：waypoint 失败中止剩余 waypoint（原实现失败后继续下发）。
          RCLCPP_WARN(get_logger(), "waypoint %zu/%zu 失败: %s",
                      waypoint_idx_ + 1, waypoints_.size(),
                      res.result ? res.result->message.c_str() : "no message");
          abort_chain("waypoint failed: " +
                      (res.result ? res.result->message : std::string("no message")));
        }
      };

  arm_client_->async_send_goal(goal, send_opt);
}

void MoveItBridge::sendGripper(int8_t part, bool open, uint64_t cid) {
  // 独立夹爪开合：只发 GripperMove。
  auto goal = GripperMove::Goal();
  goal.part = part;
  goal.open = open;

  auto send_opt = rclcpp_action::Client<GripperMove>::SendGoalOptions();
  send_opt.goal_response_callback =
      [this, cid](const GripperGoalHandle::SharedPtr & gh) {
        if (cid != chain_id_) {
          // 已被取消/替换：不再跟踪，若刚发出则立即取消
          if (gh) gripper_client_->async_cancel_goal(gh);
          return;
        }
        active_gripper_goal_ = gh;   // 持有供 cancel 用（nullptr 表示被拒）
      };
  send_opt.result_callback =
      [this, cid, part, open](const GripperGoalHandle::WrappedResult & res) {
        if (cid != chain_id_) return;  // 结果属于旧链（取消场景由 abort_chain 发失败结果）
        active_gripper_goal_.reset();
        if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
          publish_result(kResultKindGripper, part, false,
                         res.result ? res.result->message : "gripper move failed");
        } else {
          RCLCPP_INFO(get_logger(), "夹爪已%s", open ? "张开" : "闭合");
          publish_result(kResultKindGripper, part, true, "gripper done");
        }
      };
  gripper_client_->async_send_goal(goal, send_opt);
}

}  // namespace ylr1d_plan_moveit

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  auto node = std::make_shared<ylr1d_plan_moveit::MoveItBridge>(opts);
  node->init();
  // 单线程 spin：全异步回调链（IK/plan 服务响应 + ArmMove result 都由主 spin 处理，
  // 回调内只发起下一步请求，绝不阻塞）。
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}