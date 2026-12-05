# ylr1d_test — YLR1D 功能测试包

ylr1d_test 是 YLR1D 的功能测试包，以 ROS2 包形式承载统一的测试管理：串行调度各层冒烟 / 集成测试，结果落盘 `test_results/`，失败时给出「问题信息 + 解决方案建议」。

- **统一入口**（`scripts/run_tests.sh` → `run_all.py`）：按测试注册表（`TESTS`：id / Tier / 是否需 Gazebo / 默认跳过）调度，Tier0 环境检查 → Tier1 冒烟 → Tier2 集成；
- **结果落盘**：`test_results/<时间戳>/`（summary.json / summary.txt / logs/<test>.log）+ `latest/` 固定指向最近一次运行；
- **独立 launch**：需 ROS2 的测试用本包自带 launch（`plant_stack` / `plant_sim_standalone` / `test_stack`），独立进程组 + 前后清理 + 结束核查。

本包定位是各层验证的收敛地：新增 / 改动功能包时同步补充对应测试；需 ROS2 的测试独立 launch，不并入 bringup。

## 测试清单

| ID | Tier | 依赖 Gazebo | 说明 |
|----|------|:-----------:|------|
| `env` | Tier0 | 否 | 环境检查：工具链 / Python 依赖 / 工作空间（10 包已安装 + install 内容完整性）/ 配置完整性 / 残留进程 / WSL / 软渲染 + 跨层配置一致性 |
| `desc` | Tier1 | 否 | description 静态测试：xacro → URDF 导入、30 受控关节、关键限位、5 ray + imu 传感器插件 |
| `algorithm` | Tier1 | 否 | 算法层纯单元测试（零 ROS，`algorithm_unit_test`）：5 组纯控制器 compute / 参数路由（controller.* 命名）/ 异常 |
| `control` | Tier1 | 否 | 控制层冒烟（control.launch.py 内嵌算法层，脱离 Gazebo）：output 维度 4/4/4/9/9 且数值有限、param 与头文件 Params 一致、input 转发、feedback 无数据（反馈源已切感知层）、健康话题（预期 NO_CMD_SUB）、command service set_param 冒烟 |
| `hmi` | Tier1 | 否 | HMI 六面板 offscreen 启动存活（monitor / sensor / control / algorithm / plan / moveit） |
| `perception` | Tier1 | 否 | 感知层冒烟（脱离 Gazebo 假数据）：receiver 清洗（NaN→0）、estimator TD 速度估计、传感器恒等转发、guard 超限钳制、hmi 5 组分话题、joint_states 出口 30 关节等长有限、health 格式 + 轮式里程计（纯平移/纯旋转） |
| `plan` | Tier1 | 否 | 规划层静态校验：nav2_params.yaml 双层 costmap / robot_base_frame / transform_tolerance / rolling_window / goal_checker / bt 插件库存在性 / default_server_timeout / nav.launch.py 六节点不含 localization / rviz 显示项（Map 禁用、无按钮面板、无 RobotModel）+ cmd_vel_bridge `--logic-test` 18 条断言 |
| `moveit` | Tier1 | 否 | 规划层 moveit 静态校验：SRDF 三组 / 末端执行器 / 夹爪不进组 / kinematics KDL / ompl / joint_limits |
| `moveit_e2e` | Tier1 | 否 | moveit 端到端（mock 下层）：起 moveit.launch.py + mock joint_states / arm_move / gripper_move，action 客户端 7 用例（FK 自检对拍 / 组合先臂后爪 / 只臂 / 只夹爪 / 忙碌 REJECT / 取消 CANCELED / 躯干瞄准成功率）。**默认不含**，显式 `--tests moveit_e2e` 才跑 |
| `fault` | Tier1 | 否 | 故障注入 5 用例：控制层断流停止转发 / 模型冻结 / E_STOP 三态 / 健康话题死亡 / 容器 respawn。**默认不含**，显式 `--tests fault` 才跑 |
| `plant` | Tier2 | 是 | 仿真层：plant_stack launch → 6 控制器 active + /joint_states 有数据 + gzserver 存活 |
| `translate` | Tier2 | 是 | 转译层：3 action server 在线 + gripper_move goal → /desired_joint_states 收到夹指目标 |
| `sensor` | Tier2 | 是 | 传感器探测（sensors_test.world）：5 个 LaserScan 话题（雷达 + 4 超声）60s 内收到数据。**默认不含**，显式 `--tests sensor` 或 `--all` 才跑 |
| `full_flow` | Tier2 | 是 | 全流程端到端 + 内置分层隔离诊断（分层隔离诊断，失败自动补跑对应层测试） |

默认集合（8 项，均无需 Gazebo）：`env,desc,algorithm,control,hmi,perception,plan,moveit`。

## 使用方法

前置条件：工作空间已构建（存在 `install/setup.bash`；未构建先
`cd <WS_ROOT> && source /opt/ros/humble/setup.bash && colcon build`）。入口脚本自动 source
`install/setup.bash`，无需手动 source，也无需手动设 `GAZEBO_MODEL_PATH` /
`LIBGL_ALWAYS_SOFTWARE`（`plant_stack.launch.py` 内部已设置）。

```bash
# 入口脚本（自动定位工作空间根，任意目录可执行）
bash src/ylr1d_test/scripts/run_tests.sh --tests env      # 先跑环境检查（秒级）
bash src/ylr1d_test/scripts/run_tests.sh                   # 默认集（Tier0 + 默认 Tier1，约 1 分钟）
bash src/ylr1d_test/scripts/run_tests.sh --all             # 全量（含 Gazebo 类，约 3-5 分钟）
bash src/ylr1d_test/scripts/run_tests.sh --skip-gazebo     # 仅无需 Gazebo 的部分
bash src/ylr1d_test/scripts/run_tests.sh --tests algorithm # 单测

# 等价入口（需已 source install/setup.bash）
ros2 run ylr1d_test ylr1d-test --tests env
python3 -m ylr1d_test.run_all --tests env
```

从 Windows 调用 WSL 时须加 `MSYS2_ARG_CONV_EXCL="*"`（防路径转换，见 CLAUDE.md 陷阱 1）。

参数（三种方式通用）：
- `--tests <id,...>`：逗号分隔测试 id（默认 8 项）；
- `--all`：运行全部测试；`--skip-gazebo`：跳过 plant/translate/full_flow/sensor；
- `--out <dir>`：结果目录（默认 `<WS_ROOT>/test_results/`）。

退出码：任一测试 FAIL → 非 0（适合 CI 串接）；全部 PASS → 0。

## 结果落盘

```
<WS_ROOT>/test_results/<YYYYmmdd_HHMMSS>/
├── summary.json        # 结构化汇总（tests / skipped / cleanup_check）
├── summary.txt         # 人类可读汇总
└── logs/<test>.log     # 每个测试的完整日志

<WS_ROOT>/test_results/latest/   # 固定指向最近一次运行
```

`test_results/` 已加入根 `.gitignore`。

## 失败诊断

每个测试日志与汇总只给 PASS / FAIL / WARN 逐项结果；FAIL 时 runner 自动对照
`known_issues.py` 输出「可能原因 + 解决方案建议」。排查优先看 `logs/<test>.log`。

**为什么这样设计**：全流程失败的症状在最顶层、根因可能在任何一层，逐层人工排查成本高——`full_flow` 按证据链从底层向上核查，失败自动补跑对应层测试，把"整条链哪里断"收敛为"哪一层断"。

| 证据 | 条件 | 定位 → 补跑 |
|------|------|-------------|
| ① | 6 控制器 active | plant |
| ② | /joint_states 有数据 | plant |
| ③ | 3 action server 在线 | translate |
| ④ | chassis_move goal 后 desired 有期望 | translate |
| ⑤ | 5 命令话题在发 | control |
| ⑥ | 运动断言（转向/轮速） | 前五项全过 → 仿真层/时序/环境层 |

## 独立 launch 与清理核查

**为什么这样设计**：测试要验证的正是 bringup 聚合出的各层能力，若测试并入 bringup 的 launch，失败时无法区分被测层问题与编排问题；独立 launch + 独立进程组使测试互不干扰、可单层定位。

- 需 ROS2 的测试用本包独立 launch（复用而非修改 bringup）：
  - `launch/plant_stack.launch.py`：plant 单层（复用 `gazebo_position.launch.py` composition 容器，关 rviz2，world 透传）；
  - `launch/plant_sim_standalone.launch.py`：plant_sim 单组件（fault E_STOP 用例载体）；
  - `launch/test_stack.launch.py`：全栈（plant_stack + perception + control + translate），供 translate / full_flow 使用。
- 每个测试独立进程组启动、结束即 kill（`os.setsid` + `os.killpg`）；
- 测试前后清理残留（字符类 pkill 防自匹配；SIGTERM 宽限后第二遍 SIGKILL，另清陈旧 SHM 锁文件 `/dev/shm/fastrtps_port7411.lock` / `fastrtps_port7413.lock`）；
- 全部跑完后最终核查无残留，summary 给 `cleanup_check: PASS / WARN / FAIL`。

## 约定

- 新增/改动功能包时，同步在本包补充或更新对应测试（Tier0 env 检查项、Tier1 冒烟、Tier2 集成）。
- 新增/重命名关节或改限位时，同步更新各层副本并跑 env 确认跨层一致性仍 PASS。
- 需 ROS2 的测试独立 launch，不并入 bringup。
- 测试之间互不干扰：独立进程组 + 前后清理 + 结束核查无残留。

## 开发与扩展

本包扩展性的设计核心是：**注册表驱动 + 独立 launch + 进程隔离**，使"加测试、加断言、加跨层检查"都只触碰局部且互不干扰。

### 稳定契约（扩展的基础）

- **统一入口（`scripts/run_tests.sh` → `run_all.py`）**：所有测试经同一入口调度、同一退出码约定（任一 FAIL → 非 0）——这是 CI 与手动验证共用的契约，新增测试注册进去即自动获得统一调度、日志、汇总；
- **测试注册表（`TESTS`：id / Tier / 是否需 Gazebo / 默认跳过）**：每个测试的元数据集中一处，默认集、`--all` / `--skip-gazebo` 都由它驱动——扩展基于它登记新测试，不改调度骨架；
- **结果落盘格式**（`test_results/<时间戳>/` + `latest/`）：summary.json / summary.txt / logs/<test>.log 的结构稳定，`test_results/` 已加入根 `.gitignore`——扩展基于它对接 CI 或人工排查；
- **独立 launch 约定**：需 ROS2 的测试用本包自带 launch（复用而非修改 bringup），bringup 一行不改——测试与被测编排解耦；
- **独立进程组 + 前后清理 + 结束核查**：每个测试独立进程组启动、结束即 kill，全部跑完核查无残留（`cleanup_check`）——测试互不干扰的保证，新测试沿用同一机制。

### 扩展设计点

| 扩展目标 | 接入方式 | 触碰范围 |
|---------|---------|---------|
| 加新测试模块 | 新 `ylr1d_test/*.py` + 注册进 `run_all.py` 的 `TESTS` | 需 ROS2 的测试用自带独立 launch |
| 加断言 | 对应测试模块 | 与发布端语义共用 `health_parse.hpp` 约定；改后必须重编 `ylr1d_test`（install 旧副本静默生效） |
| 加跨层一致性检查 | `env_test.py` | 改限位/分组/关节时同步各层副本后跑 env |

### 验证

本包自身即测试包，验证即运行测试本身：

- 入口：`bash src/ylr1d_test/scripts/run_tests.sh`（默认集 8 项全 PASS：env / desc / algorithm / control / hmi / perception / plan / moveit）；
- 全量：`bash src/ylr1d_test/scripts/run_tests.sh --all`（另含需 Gazebo 的 Tier2：plant / translate / full_flow / sensor）；
- 单测：`--tests <id>`；跳过需 Gazebo：`--skip-gazebo`。