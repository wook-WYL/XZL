# YLR1D 接口速查

> **定位**：开发手册——按层组织的全局关键接口清单。读者：对接 / 调试 / 查接口时。
> **入口关系**：根 [README.md](../README.md)（门面）→ 本手册；架构理解见 [architecture.md](architecture.md)；完整接口与参数见各包 README（链接见 [根 README 文档导航](../README.md#五文档导航)）。

> 此处仅列**跨层关键接口**；每层内部接口（参数、launch 用法）见对应包 README。

## 规划层（nav2 导航 + MoveIt2 机械臂）

**输入**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | 导航目标（map 系 x/y/yaw），决策层 / HMI 调用 |
| `/plan/moveit/moveit_move` | `ylr1d_plan_moveit/MoveItMove`（action） | 机械臂组合目标：`part`（0=躯干 / 1=左臂 / 2=右臂）+ `pose`/`joint_positions` + `gripper_mode`（-1/0/1），位姿统一 Link_Base 系 |

**输出**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | nav2 连续速度指令，经 `cmd_vel_bridge` 离散为转译层 `ChassisMove` 分段 action |
| `/plan/moveit/{moveit_goal,gripper_goal,control,result}` | 内部原子话题 | `moveit_goal_server` 组合编排（先臂后爪）与 bridge 的内部通道；`result` 为结构化 `PlanMoveResult`（kind 0=臂 / 1=夹爪 + success + message） |

## 转译层（上层动作 → 关节期望）

**输入**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/chassis_move` | `action` | 底盘运动：平移 / 旋转 / 停车（先转向后移动两阶段） |
| `/arm_move` | `action` | 躯干 / 左臂 / 右臂关节位置目标 |
| `/gripper_move` | `action` | 夹爪开合 |

**输出**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/desired_joint_states` | `sensor_msgs/JointState` | 解算后的期望关节位置 / 速度，控制层采样保持 |

## 控制层（数据中枢，含算法层六接口）

**输入**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/desired_joint_states` | `sensor_msgs/JointState` | 期望关节位置 / 速度（来自 HMI / 转译层） |
| `/ctrl/<组>/output` | `std_msgs/Float64MultiArray` | 算法层输出加速度 u（组：steering / wheels / torso / left_arm / right_arm） |
| `/perception/joint_state` | `ylr1d_perception/JointStateEstimate` | 感知层数据核查后的 5 组位置 / 速度 / 加速度——**控制层反馈源**（模型预测器取其测量作互补校正） |

**输出**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/ctrl/<组>/{input,feedback,param,state}` | input/output `Float64MultiArray`，feedback `JointGroupEstimate`，param/state `ylr1d_algorithm/*Params/*State` | 期望 / 反馈（模型预测器封装）/ 参数展示 / PID 状态 |
| `/ctrl/<组>/command` | `ylr1d_algorithm/ControllerCommand`（srv） | 运行期调参（get/set param、get/set state 等），**仅 service 可写** |
| `/plant/<组>/cmd` | `std_msgs/Float64MultiArray` | 加速度转发给仿真层（plant_sim 采样保持后积分） |
| `/health/{chassis_control,arm_control}` | `std_msgs/String` | 控制层健康状态（OK / STALE / NO_CMD_SUB / AWAITING_ACCEL，每 500ms） |

## 感知层（接收 / 清洗 / 估计 / 分发）

**输入**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 30 关节全量反馈（position / velocity / effort；prismatic 初始 NaN，由 `joint_state_receiver` 清洗） |
| Gazebo 原始传感器话题 | 27 路（Image / CameraInfo / PointCloud2 / LaserScan / Imu） | 经接收层恒等转发到内部 `/perception_self/sensors/*` |

**输出**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/perception/sensors/joint_states` | `sensor_msgs/JointState` | 清洗后全量干净关节（等长校验 + NaN→0，100Hz），供 rsp / plant_sim / translate 消费 |
| `/perception/joint_state` | `ylr1d_perception/JointStateEstimate` | 5 组部位位置 / 速度 / 加速度（机械臂组 TD 估计，steering/wheels 透传）——控制层反馈源 |
| `/perception/sensors/*` | 27 路原传感器类型 | 对外恒等转发（供 HMI / rviz 消费） |
| `/perception/hmi/joints/<组>` | `sensor_msgs/JointState` | 按 5 组分话题出**纯原始**关节（不含 TD 估计、不钳制） |
| `/perception/odometry` | `nav_msgs/Odometry` | 轮式里程计对外出口（内部 `/perception_self/odometry` 直通，供 robot_localization 等消费） |
| `/perception/health` | `std_msgs/String` | 感知层健康状态（OK / STALE:<传感器标签>，每 500ms） |

## 仿真层（Gazebo 中控）

**输入**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/plant/<组>/cmd` | `std_msgs/Float64MultiArray` | 控制层加速度命令（plant_sim 100Hz 积分成位置 / 速度） |

**输出**：

| 接口 | 类型 | 说明 |
|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 30 关节反馈（100Hz） |
| `*_controller/commands` × 5 | `std_msgs/Float64MultiArray` | 各控制器命令：位置组 position / wheels velocity（effort 方案为 `*_effort_controller/commands`） |
| `/health/plant_sim` | `std_msgs/String` | 仿真层健康状态（OK / AWAITING_FEEDBACK / AWAITING_ACCEL / E_STOP，每 500ms） |

> 健康话题统一约定（控制 / 仿真 / 感知三层的状态语义与解析）见 [CLAUDE.md](../CLAUDE.md) 陷阱 18。