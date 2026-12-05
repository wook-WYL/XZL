# ylr1d_bringup — 一键启动编排

## 一、简介

ylr1d_bringup 是一键启动编排包，以 ROS2 launch 包形式聚合 `ylr1d_plant` / `ylr1d_perception` / `ylr1d_control` / `ylr1d_translate` / `ylr1d_hmi` / `ylr1d_plan_nav` / `ylr1d_plan_moveit` 的 launch 为单一 `ros2 launch` 入口，**不含节点**，仅做 launch 编排与参数透传。

- **四套链路**：control / translate / plan_nav / plan_moveit 四个 launch，各聚合对应层栈（见 §二 表）；
- **固定时延分层**：`TimerAction` 按 0s / 30s / 40s / 50s 分层启动各层（见 §六）；
- **运行环境注入与互斥**：`ROS_LOCALHOST_ONLY=1`（plan 两栈另注入 `YLR1D_DISABLE_CAMERAS=1`）+ 单实例互斥锁。

本包只解决"按正确时序与顺序把各层拉起来"，不含任何业务逻辑；各层能力由对应包提供，验证由各层测试与实跑承担。使用即 `ros2 launch ylr1d_bringup bringup_<链路>.launch.py`。

## 二、功能定位

- **架构位置**：最顶层，纯启动编排（各功能包之上）。
- **职责**：
  - 按固定时延分层把仿真层（Gazebo + ros2_control）、感知层、控制层（内嵌算法层）、转译层、HMI 聚合为单个 `ros2 launch` 入口；
  - 注入运行环境（`ROS_LOCALHOST_ONLY=1`；plan 两栈另注入 `YLR1D_DISABLE_CAMERAS=1`）；
  - 单实例互斥（`/tmp/ylr1d_bringup.lock`）；
  - 参数透传（`world` / `rviz`）——不含节点、不定义任何接口，只 include 其他包的 launch。

四套链路：

| Launch | 内容 | 适用场景 |
|--------|------|----------|
| `bringup_control.launch.py` | 仿真层 + 感知层 + 控制层（内嵌算法层）+ 控制 HMI + 传感器面板 | 控制层 HMI 直调关节 |
| `bringup_translate.launch.py` | 仿真层 + 感知层 + 转译层跨包 composition + 转译 HMI + 传感器面板 | 语义动作（action 驱动） |
| `bringup_plan_nav.launch.py` | 仿真层 + 感知层 + 定位 + 转译层 + nav2/bridge + 规划 HMI | nav2 导航（world:=nav_test.world） |
| `bringup_plan_moveit.launch.py` | 仿真层 + 感知层 + 转译层 + MoveIt 规划 + 规划 HMI | MoveIt2 机械臂规划 |

## 三、包结构

```
ylr1d_bringup/
├── launch/
│   ├── bringup_control.launch.py
│   ├── bringup_translate.launch.py
│   ├── bringup_plan_nav.launch.py
│   ├── bringup_plan_moveit.launch.py
│   └── python_utils/bringup_lock.py   # 单实例互斥锁（O_EXCL 原子创建，OnShutdown 释放）
└── package.xml
```

无构建产物（纯 launch 安装）。

## 四、接口

无运行期接口（不启动节点、不发布/订阅话题、不起 action server），仅 launch 参数透传：

| 参数 | 默认 | 去向 | 说明 |
|------|------|------|------|
| `world` | `empty.world` | `ylr1d_plant gazebo_position.launch.py` | Gazebo 世界文件名（`ylr1d_description/worlds/` 下） |
| `rviz`（仅 plan_nav） | `true` | `nav.launch.py` | 是否起规划 rviz2 |

## 五、配置

- 环境由被包含的 launch 自带（`LIBGL_ALWAYS_SOFTWARE=1`、`GAZEBO_MODEL_PATH`、`LD_LIBRARY_PATH`、spawner `TimerAction` 时序），本包无需重复处理。
- package.xml 的 exec_depend 已声明 launch / launch_ros / ylr1d_plant / ylr1d_perception / ylr1d_control / ylr1d_translate / ylr1d_hmi；plan 两栈还依赖 ylr1d_plan_nav / ylr1d_plan_moveit（未声明，安装场景需自行保证）。

## 六、关键机制

### 固定时延分层启动

**为什么这样设计**：各层就绪存在硬依赖——控制层反馈依赖感知层 `/perception/joint_state`（感知层须与仿真层同 0s 起）；仿真层 controller_manager 就绪实测波动 22-63s（上层须等它）。WSL 下事件驱动（检测就绪再起上层）在 Fast DDS 发现不稳时不可靠，固定时延是"取快 + 时序可预测"的取舍。

**当前实现**：四个 launch 都用 `TimerAction` 固定时延分层，不抽公共框架、不用事件驱动：

| 时刻 | bringup_control | bringup_translate | bringup_plan_nav | bringup_plan_moveit |
|------|-----------------|-------------------|------------------|--------------------|
| 0s | 仿真层（Gazebo + rviz2）+ 感知层 + 传感器面板 | 同左 | 仿真层（plant_rviz:=false）+ 感知层 + 定位 | 仿真层（plant_rviz:=false）+ 感知层 |
| 30s | 控制层（内嵌算法层 composition） | 跨包 composition（控制 + 算法 + 转译） | 转译层跨包 composition | 同左 |
| 40s | 控制层 HMI | 转译层 HMI | nav2 栈 + cmd_vel_bridge + 规划 rviz2 | move_group + bridge + goal_server + rviz |
| 50s | — | — | hmi_plan | hmi_moveit |

动机（本包视角）：
- 感知层与仿真层同 0s：控制层反馈依赖感知层 `/perception/joint_state`，须同起；
- 控制/转译 30s：仿真层 controller_manager 就绪实测波动 22-63s，30s 覆盖快场景；慢场景下上层会短暂降级（NO_CMD_SUB / AWAITING），就绪后自动恢复；
- 上层与 HMI 40s/50s：链路就绪后打开即用；plan 栈 HMI 依赖 nav2/moveit 40s 激活。

**可替换点**：如需严格"就绪即启动"，可改事件驱动（检测 controller_manager active 再起上层），需同步改四个 launch 与注释。

### 单实例互斥锁

**为什么这样设计**：四套链路都含仿真层 Gazebo，并行启动会抢 Gazebo 11345 端口互相冲突；互斥锁保证同一时刻只有一个 bringup 存活。

**当前实现**：`launch/python_utils/bringup_lock.py` 在 `generate_launch_description` 阶段 `O_CREAT|O_EXCL` 原子创建 `/tmp/ylr1d_bringup.lock`（内容含 pid）；持锁进程存活时第二个 bringup 直接报错拒绝启动；正常退出 / Ctrl-C 经 `OnShutdown` 释放；`kill -9` 残留锁由 stop_all.sh 删除，下次启动按 pid 存活检测自动清陈旧锁重试。

**可替换点**：锁机制为固定框架；如需并行多实例（不同 world）需改锁粒度。

### 环境注入与参数隔离

**为什么这样设计**：WSL 下 Fast DDS multicast 发现极慢，同步 service 调用等 discovery 超时/卡死——`ROS_LOCALHOST_ONLY=1` 把节点限制在 loopback DDS 组（单机仿真绕开 multicast，同步 service 立即响应），且必须对 launch 的所有子进程一致生效（单独起进程不设同一变量则出组、互相看不见）；launch include 共享同一 context，子 launch 里同名参数声明会覆盖父层参数（实测出现规划 rviz 不启动 / 多起 rviz），故参数改名隔离。

**当前实现**：顶层 `SetEnvironmentVariable("ROS_LOCALHOST_ONLY","1")`；plan 两栈另注入 `YLR1D_DISABLE_CAMERAS=1`（plant 把相机类 sensor 的 update_rate 置 0，gzserver CPU 显著下降；感知层 image/pointcloud 无数据，导航/机械臂核心链路不受影响）。include 子 launch 的参数已改名隔离（`plant_rviz` / `loc_rviz` / `rviz`）。

**可替换点**：机械臂视觉抓取需要相机时，去掉 plan 两栈的 `YLR1D_DISABLE_CAMERAS` 注入即可。

## 七、已知限制与注意事项

1. 四栈共享同一把互斥锁，不能同时启动（都含仿真层 Gazebo）。
2. WSL 下启动慢：从 launch 到控制器 active 需 30-60s，用 `ros2 control list_controllers` 轮询，不能抢跑。
3. 依赖顺序：任何一环失败需整栈重启；仿真层残留 gzserver/gzclient 由 plant launch 启动前预清理（`pkill -x`），异常退出（kill -9）后用根目录 `stop_all.sh` 一键清理。
4. 本包聚合 position 方案（`gazebo_position.launch.py`）；effort 力控调试需单独启动 `ylr1d_plant gazebo_effort.launch.py`，不与 bringup 聚合。

## 八、开发与扩展

本包扩展性的设计核心是：**编排与业务解耦（只 include 不实现）+ 分层时序集中 + 参数改名隔离**，使"加链路、调时序、换世界、开相机"都在 launch 层面完成。

### 稳定契约（扩展的基础）

- **四套链路聚合入口**：每个 bringup launch 是"include 哪些子 launch + 何时起"的编排清单——新增链路照骨架复制，各层能力由对应包提供，本包不新增节点；这个契约稳定，因为各层 launch 入口（plant / control / translate / hmi / plan 各栈）是包级接口；
- **固定时延分层**：0s 仿真层+感知层 → 30s 控制/转译 → 40s nav2/moveit → 50s 规划 HMI 的时序是各层就绪依赖的体现（感知层须与仿真层同起、上层须等 controller_manager 就绪）；扩展基于它调整时延而不改变分层结构；
- **`ROS_LOCALHOST_ONLY` 顶层注入 + plan 两栈 `YLR1D_DISABLE_CAMERAS` 注入**：环境变量在顶层一次性注入，保证全树一致（单独起进程出组会互相看不见）；扩展基于它在顶层增删环境注入；
- **参数改名隔离**（`plant_rviz` / `loc_rviz` / `rviz`）：避免 launch include 共享 context 导致同名参数覆盖——新 include 子 launch 时沿用"参数改名"约定；
- **单实例互斥锁**：`/tmp/ylr1d_bringup.lock` 的原子创建 / 释放 / 残留清理是防并行冲突的固定框架。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 加 / 删聚合的 launch | 对应 bringup launch 的 `_include(...)` 列表 | 改后必须重编 `ylr1d_bringup`（install 旧版静默生效） |
| 调启动时序 | 四个 launch 的 `TimerAction(period=...)` | 须同步改四 launch 注释与 CLAUDE.md 陷阱 19 |
| 换 Gazebo world | launch `world:=<文件名>` | world 在 `ylr1d_description/worlds/` |
| 开相机（机械臂视觉） | 去掉 plan 两栈 `YLR1D_DISABLE_CAMERAS` 注入 | gzserver CPU 上升，感知层图像链路恢复 |

### 验证

本包无独立测试（纯编排、无运行期接口），验证靠被聚合各层测试与实跑：

- 各层测试由 `ylr1d_test` 包承担（Tier1 冒烟 + Tier2 集成，如 `bash src/ylr1d_test/scripts/run_tests.sh --tests plan`）；
- 实跑验证：`ros2 launch ylr1d_bringup bringup_<链路>.launch.py` 后轮询 `ros2 control list_controllers` 全部 active；任意两个 bringup 并行启动应被互斥锁拒绝。