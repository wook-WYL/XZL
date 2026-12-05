# ylr1d_plan_moveit — 规划层 MoveIt2 机械臂规划

## 一、简介

ylr1d_plan_moveit 是规划层（`src/ylr1d_plan/`）的机械臂规划包，以 ROS2 包形式承载「决策层（`/plan/moveit/moveit_move` action）→ MoveIt 规划 → 转译层执行」链路：move_group 提供 IK + 避障规划，`moveit_goal_server` 对决策层 action 做组合编排（先臂后爪），`moveit_bridge` 把内部原子目标转成规划请求、轨迹离散为 waypoint 逐段下发转译层执行。

- **move_group 装配**（`launch/move_group.launch.py` + `scripts/gen_moveit_config.py` 生成的 `config/`）：IK（`/compute_ik`）+ 避障运动规划（`/plan_kinematic_path`）；
- **moveit_goal_server**：对外 action 服务端，组合编排（先臂后爪 / 忙碌 REJECT / 取消 CANCELED）；
- **moveit_bridge**：part 路由 + 全异步回调链 + 轨迹离散（`TrajectoryDiscretizer` / `StepDiscretizer`）；
- **torso_aim**：躯干瞄准解算器（纯 C++，FK + 多起点 LM），把瞄准目标点解成 4 关节角。

本包只负责"算"与编排，关节运动执行走转译层（不绕开控制闭环）；抓取序列由决策层用原子接口（臂位姿 + 夹爪开合）自行编排。与 `ylr1d_plan_nav` 平级、彼此独立。推荐经 `ros2 launch ylr1d_bringup bringup_plan_moveit.launch.py` 一键启动；仅起 MoveIt 栈用 `ros2 launch ylr1d_plan_moveit moveit.launch.py`（rviz 默认开，`rviz:=false` 关；无 `/clock` 的测试场景用 `use_sim_time:=false`）。

## 二、功能定位

- **架构位置**：仿真层（`ylr1d_plant`）+ 感知层 + 转译层之上；决策层（HMI / 测试）与 MoveIt 之间。
- **职责**：
  - move_group 提供 IK（`/compute_ik`）+ 避障运动规划（`/plan_kinematic_path`）；
  - moveit_goal_server 接收决策层 action 目标并组合编排（先臂后爪，夹爪失败 ABORT / 忙碌 REJECT / 取消 CANCELED）；
  - moveit_bridge 把内部原子目标转成规划请求，轨迹离散为 waypoint 逐段下发转译层 `ArmMove` / `GripperMove`，全部执行完成后经 `/plan/moveit/result` 回报；
  - `torso_aim.hpp` 把躯干瞄准目标点解成 4 关节角（直出关节角走既有关节规划链）；
  - 边界：关节运动执行走转译层（不绕开控制闭环）；抓取序列由决策层用原子接口自行编排。

## 三、包结构

```
ylr1d_plan_moveit/
├── scripts/gen_moveit_config.py    # xacro → moveit_config（SRDF/kinematics/joint_limits/
│                                   #   ompl/pilz_cartesian_limits/moveit_controllers）
├── action/MoveItMove.action        # 对外组合目标（part + pose/joint_positions + gripper_mode）
├── msg/                            # MoveItGoal / GripperGoal / MoveItControl / PlanMoveResult
├── include/ylr1d_plan_moveit/
│   ├── moveit_bridge.hpp           # bridge 节点声明（part 路由 + 全异步回调链）
│   ├── torso_aim.hpp               # 躯干瞄准解算器（纯 C++，FK + 多起点 LM）
│   └── trajectory_discretizer.hpp  # 轨迹离散接口 + StepDiscretizer 等距实现
├── src/                            # moveit_bridge.cpp / moveit_goal_server.cpp
├── launch/                         # moveit.launch.py（全栈）/ move_group.launch.py（仅 move_group）
├── config/*                        # moveit_config 生成产物（随包安装）
├── CMakeLists.txt                  # rosidl_generate_interfaces（msg + action）+ 两个可执行
└── package.xml
```

构建产物：`moveit_bridge` / `moveit_goal_server` 两个可执行 + msg/action 接口。

## 四、接口

### 输入

| 接口 | 类型 | 来源 | 说明 |
|------|------|------|------|
| `/plan/moveit/moveit_move` | `ylr1d_plan_moveit/MoveItMove`（action server） | 决策层（HMI / 测试） | 对外组合目标：part + pose / joint_positions + gripper_mode（-1 不动 / 0 张开 / 1 闭合） |
| `/plan/moveit/moveit_goal` | `MoveItGoal` | goal_server | 臂 / 躯干原子目标（下发 bridge 规划） |
| `/plan/moveit/gripper_goal` | `GripperGoal` | goal_server | 夹爪开合原子目标（part 0=左 1=右 + open，与臂解耦） |
| `/plan/moveit/control` | `MoveItControl` | goal_server | 控制指令：`cancel` 由 bridge 消费、`set_aim_distance` 由 goal_server 消费 |
| `/plan/moveit/result` | `PlanMoveResult` | bridge | 执行结果（kind 0=臂/躯干 1=夹爪 + success + message），goal_server 跟踪两段完成 |
| `/perception/sensors/joint_states` | `sensor_msgs/JointState` | 感知层 | 规划 start_state（棱柱关节 NaN 已清洗） |

目标语义（`MoveItMove`）：`part` 0=躯干 1=左臂 2=右臂（与转译层 ArmMove 一致），越界 REJECT；`joint_positions` 非空优先（数量校验：躯干 4 / 臂 7），否则 `pose`（Link_Base 系；frame 空 = 不动臂）；`part=0` 时 `pose.position` = 瞄准目标点、`pose.orientation` 由解算器生成（输入忽略），目标不可达（方向盲区）ABORT，期望观测距离 `aim_distance` 默认 0.5m（经 `set_aim_distance` 调整，范围 [0.1, 3.0]）；臂空 + gripper_mode<0 → REJECT，臂空 + gripper_mode>=0 → 只夹爪。

### 输出

| 接口 | 类型 | 去向 | 说明 |
|------|------|------|------|
| `/plan/moveit/moveit_goal` | `MoveItGoal` | bridge | 臂 / 躯干规划请求 |
| `/plan/moveit/gripper_goal` | `GripperGoal` | bridge | 夹爪开合请求 |
| `/plan/moveit/control` | `MoveItControl` | bridge / goal_server | cancel / set_aim_distance 控制 |
| `/plan/moveit/result` | `PlanMoveResult` | goal_server | 执行结果回报 |
| `/arm_move` | `ylr1d_translate/ArmMove`（action client） | 转译层 | 逐 waypoint 下发关节目标（等 succeeded 再发下一个） |
| `/gripper_move` | `ylr1d_translate/GripperMove`（action client） | 转译层 | 夹爪执行 |
| `/compute_ik` | `moveit_msgs/GetPositionIK`（service client） | move_group | 无碰撞 IK 求解（avoid_collisions=true） |
| `/plan_kinematic_path` | `moveit_msgs/GetMotionPlan`（service client） | move_group | 关节目标运动规划（start_state 取感知层） |

## 五、配置

moveit_config 由 `scripts/gen_moveit_config.py` 从 xacro 生成（随包安装到 config/）：

| 文件 / 项 | 说明 |
|-----------|------|
| `ylr1d.srdf` | torso/left_arm/right_arm 三规划组 + 末端执行器（Link_LeftArm7/RightArm7）+ 相邻碰撞矩阵；夹爪关节不进组 |
| `kinematics.yaml` | 三组均 KDL（`kdl_kinematics_plugin/KDLKinematicsPlugin`，timeout 0.5） |
| `ompl_planning.yaml` | `planning_plugin: ompl_interface/OMPLPlanner` + 官方 request_adapters；组级 planner 用 RRTConnect |
| `joint_limits.yaml` | 全部非固定关节（含轮/转向/夹指，含速度限位） |
| `pilz_cartesian_limits.yaml` / `moveit_controllers.yaml` | MoveItConfigsBuilder 期望的占位（执行不走 FollowJointTrajectory，走转译层 ArmMove） |
| planning frame | Link_Base；位姿目标统一 Link_Base 系 |

依赖：`moveit_msgs` / `moveit_ros_planning_interface` / `ylr1d_translate`（ArmMove / GripperMove）等；运行期 `moveit_configs_utils` / `moveit_ros_move_group` / `kdl_kinematics_plugin`（package.xml 已声明 exec_depend）。

## 六、关键机制

### 不走 MoveGroupInterface，改走 move_group 底层服务

**为什么这样设计**：MoveGroupInterface 多实例内部 executor 与主 spin 冲突会卡死（规划不返回）；`wait_for` 不处理响应（超时）；MultiThreaded 线程池被阻塞 wait 耗尽；`spin_until` 嵌套 spin 卡死——多实例 / 同步等待形态在 WSL Fast DDS 下不可靠。改用 move_group 底层服务 + 全异步回调链（回调内只发起下一步请求，绝不阻塞）是验证过的稳定形态。

**当前实现**：bridge 调 `/compute_ik` → `/plan_kinematic_path` 全异步回调链；规划看门狗 20s；结果语义 = **执行完成**（规划成功不立即发成功）。

**可替换点**：改规划策略（IK 求解 / 规划器 / 超时）改 `gen_moveit_config.py` 与 bridge 请求参数。

### 轨迹离散执行

**为什么这样设计**：MoveIt 只负责"算"，执行走转译层 `ArmMove` action；转译层一次只执行一个目标，MoveIt 轨迹必须离散为 waypoint 序列逐段下发（等 succeeded 再发下一个），且任一 waypoint 失败须中止剩余链。

**当前实现**：`StepDiscretizer` 等距采样（默认 0.15 rad）→ 逐 waypoint 发 ArmMove；目标链代数 `chain_id_`（新目标 / 取消自增，在途回调持捕获值比对失配即丢弃——取消后旧链回调不再续链）。

**可替换点**：换离散算法（匀速 / 变速采样）实现 `TrajectoryDiscretizer` 接口，bridge 构造一处更换。

### 躯干视觉瞄准

**为什么这样设计**：相机 `Link_GlobalCameraSensor` 在 torso 组外（固定关节下游）→ 输出相机位姿走 IK 不可用（KDL 插件 tip 指相机则初始化报错；解位形 yaw 与当前位相差可达 2.5 rad，KDL 局部收敛跨不过去，`/compute_ik` 恒 NO_IK_SOLUTION）；OMPL 无种子依赖，可直接规划关节目标 → 解算器直出 4 关节角走既有关节规划链。

**当前实现**：`torso_aim.hpp` 纯 C++ 解算器（链常量硬编码自 xacro，限位单一来源 `ylr1d_description/config/joint_config.hpp`）：多起点 LM（方位角引导 yaw ±0.6 + ±π，取 ray_error 最小），求相机 +X 光轴穿过目标点的 4 关节角（yaw + 两个非共面 tilt；升降负责距离软约束）；可行判定 ray_error<3cm 且 0.05m<距离<8m。`--fk-self-test` 模式与 move_group `/compute_fk`（KDL）对拍（7 样本 pos_err=0）；`--aim-self-test` 纯数学自检（5 目标 ≥3 可行）。

**可替换点**：改距离 / 求解策略（LM 权重、约束、起点集合）只动 `torso_aim.hpp`。

### 组合编排（先臂后爪）

**为什么这样设计**：决策层要"一步到位"的组合目标（臂 + 夹爪），执行层只有原子接口（臂位姿 / 夹爪开合）；goal_server 把组合目标拆成原子话题下发并跟踪两段完成，夹爪失败整单 ABORT——组合语义收敛在 goal_server，原子接口仍可供决策层单独编排复用。

**当前实现**：对外 action 拆成内部原子话题下发 bridge（先臂后爪），经 `/plan/moveit/result` 跟踪两段完成；单段超时 90s；取消走内部控制通道（2s 宽限后 CANCELED 收尾）。

**可替换点**：新增组合语义改 `startArmSegment` / `startGripperSegment` 编排，原子接口与 bridge 不动。

## 七、已知限制与注意事项

1. 启动必须"停干净 + 同组"：残留进程 / SHM 锁会占 FastDDS 端口 7411/7413 → move_group RTPS 初始化失败、`/compute_ik` 不注册；单独启动的 ROS2 进程（含 hmi、CLI）须带 `ROS_LOCALHOST_ONLY=1`（与 bringup 树同 DDS 组）。
2. WSL 高负载下 move_group 偶发卡死（碰撞几何初始化 "too many vertices"）——重启栈 / 降负载通常自愈；mock 端到端测试规避该环境敏感。
3. move_group 服务就绪慢（约 100s）：40s/50s 固定分层下首个目标可能早于服务就绪；bridge 服务等待已放宽到 5s（首个目标重试或稍等）。
4. 位姿目标统一 Link_Base 系：躯干转向后，臂的固定 Link_Base 位姿可能不可达（IK 失败属几何事实）；臂目标建议在躯干目标位形下用 TF 查询可达位姿。
5. start_state 依赖感知层 `/perception/sensors/joint_states`（感知层须并入；棱柱关节 NaN 已清洗，不用原始 `/joint_states`）。

## 八、开发与扩展

本包扩展性的设计核心是：**对外 action 语义稳定 + 内部机制模块化**（服务调用 / 轨迹离散 / 瞄准解算 / 组合编排各自独立），使"换离散、改规划、加接口、调瞄准"都不触碰对外契约。

### 稳定契约（扩展的基础）

- **对外 action `/plan/moveit/moveit_move`**：part（0=躯干 1=左臂 2=右臂，与转译层 ArmMove 一致）+ pose / joint_positions + gripper_mode 的目标语义是决策层与本包的契约，hmi / 测试 / 文档都按它编写；扩展新能力在其内部进行，对外语义不动；
- **内部四话题**（`/plan/moveit/moveit_goal` / `gripper_goal` / `control` / `result`）：goal_server ↔ bridge 的原子接口，统一 `/plan/moveit/` 前缀；新增控制指令只加 `control` 的 command 分支，原子话题集合稳定；
- **位姿统一 Link_Base 系**：规划 frame 与目标坐标系固定为机器人基座系，避免躯干转向后坐标系漂移；扩展（如新增规划组）沿用同一 frame 约定；
- **服务 API + 全异步回调链**：bridge 与 move_group 的交互形态（底层服务、回调内不阻塞）是稳定性契约——新规划需求沿用同一形态，不引入多实例 / 同步等待；
- **轨迹离散接口 `TrajectoryDiscretizer`**：离散算法与 waypoint 下发链路解耦，扩展换算法不触碰执行逻辑；
- **夹爪不进规划组**：夹爪由 `gripper_goal` 独立开合，与关节规划解耦——决策层可单独控制夹爪，新增夹爪行为不影响规划组。

### 扩展方向

本包基于 **MoveIt2 开放架构**搭建：kinematics / 规划器 / 规划场景均为 MoveIt 插件化、参数化组件（配置由 `gen_moveit_config.py` 从 xacro 生成），扩展主要沿 MoveIt 生态进行：

| 扩展方向 | 依托机制 | 说明 |
|---------|---------|------|
| 换 IK 求解器（KDL → TRAC-IK / IKFast 等） | MoveIt kinematics 插件 + `kinematics.yaml` | 生成脚本 / 配置层面更换，先 `--tests moveit` 静态校验 |
| 换 / 调运动规划器（OMPL 参数；pilz / CHOMP / STOMP 等） | MoveIt planning 插件 + `ompl_planning.yaml` | 同上 |
| 加规划组 / 末端执行器（如加工具） | `gen_moveit_config.py`（SRDF 生成）+ xacro | 规划组名 / part 语义与转译层 `ArmMove` 对齐 |
| 加决策层编排能力（抓取序列 / 多段组合） | 本包 `moveit_goal_server` 组合编排 | 原子接口与 bridge 不动，扩展组合语义 |
| 换轨迹离散算法（等距 → 匀速/变速采样） | 本包 `TrajectoryDiscretizer` 接口 | 实现接口，bridge 构造一处更换 |
| 改躯干瞄准（距离策略 / 求解策略） | 本包 `torso_aim.hpp` | `--fk-self-test` / `--aim-self-test` 回归 |

### 验证

本包的验证由 `ylr1d_test` 包承担：

- **Tier1 `moveit` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests moveit`——安装副本 SRDF 三组与 URDF 一致 / 末端执行器 / 夹爪不进组 / kinematics KDL / ompl / joint_limits（零 DDS）；
- **Tier1 `moveit_e2e` 测试**：`bash src/ylr1d_test/scripts/run_tests.sh --tests moveit_e2e`——起 moveit.launch.py + mock 下层（joint_states / arm_move / gripper_move），action 客户端 7 用例（FK 自检对拍 / 组合先臂后爪 / 只臂 / 只夹爪 / 忙碌 REJECT / 取消 CANCELED / 躯干瞄准成功率）；
- **闭环验证**：经 `bringup_plan_moveit` 实跑（hmi_moveit 下发目标），仿真层 / 感知层 / 转译层链路全接。