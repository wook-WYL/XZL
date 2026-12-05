# YLR1D — 复合移动机器人控制仿真系统

> 双机械臂 + 全向四轮底盘 + 升降躯干 ｜ **ROS2 Humble + Gazebo Classic** ｜ 30 关节 / 27 路传感器 / 11 个 ROS2 包 / 14 项自动化测试

---

## 一、项目简介

YLR1D 是一套**双机械臂 + 全向四轮底盘 + 升降躯干**复合移动机器人（30 关节）的**仿真控制平台**，基于 ROS2 Humble + Gazebo Classic 搭建，覆盖从模型资产、仿真、感知、控制、规划到人机交互的完整软件栈（11 个 ROS2 包），并配套自研功能测试体系。

**关键特性**：

1. **分层解耦架构**：模型资产 → 仿真层 → 感知层 → 控制层（算法 / 控制分离）→ 转译层 → 规划层 → HMI；
2. **算法 / 控制分离**：算法层只负责维护**控制律**（实现为纯 C++ 控制器库），控制层只做**采样保持与信息调度**，仿真层负责软件仿真并与 Gazebo 对接——"换算法不动框架"；
3. **模型预测器反馈封装**：虚拟对象积分 + 感知层测量互补校正替代原始传感器反馈，从机制上消除高延迟闭环的震荡（实测 torso 阶跃 peak-peak 0.0258、超调 3%）；
4. **服务化调参**：运行期仅经 service 修改控制器参数（kp/ki/kd/output_limit），参数即代码、变更可审计；
5. **决策友好接口**：转译层把"关节坐标"升级为高级指令（底盘三模式 / 机械臂 / 夹爪），供上层（HMI / 规划层）经 action 直接调用；规划层提供 nav2 导航与 MoveIt2 机械臂（含躯干视觉瞄准）；
6. **感知层统一清洗与分发**：NaN→0、TD 速度估计、数据核查、内部 / 对外前缀隔离——"脏数据不出感知层"；
7. **工程化完备**：健康话题三层统一、E_STOP 急停、单实例互斥锁、故障注入测试、14 项自动化回归。

## 二、系统架构总览

![系统架构图](docs/images/Architecture.png)

```
   模型资产：ylr1d_description（xacro / meshes / config / world / rviz / C++ 配置头）
   编排聚合：ylr1d_bringup（四套一键启动）
   质量保障：ylr1d_test（14 项自动化测试）
   人机交互接口：ylr1d_hmi
```

**两条主要数据流及核心节点**：

- **控制链路**（控制指令逐层下传）：决策层 / 规划层 HMI → 规划层 / 转译层 HMI → 转译层 / 控制层 HMI → 控制层（<-> 算法层） → 仿真层 → Gazebo；
- **反馈回路**（传感器信息收集派发）：Gazebo 原始传感器与关节状态 → 感知层 → 控制层 → 算法层闭环；
同时对外分发 27 路传感器供 HMI 展示。

> 架构与分层设计详解见 [docs/architecture.md](docs/architecture.md)；接口清单见 [docs/api-reference.md](docs/api-reference.md)。

## 三、快速开始

### 构建

```bash
source /opt/ros/humble/setup.bash
cd <工作空间根目录>
colcon build
source install/setup.bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$(pwd)/src
```

### 一键启动（推荐）

```bash
# 控制链路：Gazebo + 仿真层 + 感知层 + 控制层（内嵌算法层）+ HMI（控制 / 传感器面板）
ros2 launch ylr1d_bringup bringup_control.launch.py

# 转译层链路：控制链路 + 转译层 + HMI（转译面板）
ros2 launch ylr1d_bringup bringup_translate.launch.py

# 规划层导航链路：控制链路 + 转译层 + 规划层 nav2（含定位）+ 规划 HMI
ros2 launch ylr1d_bringup bringup_plan_nav.launch.py world:=nav_test.world

# 规划层机械臂链路：控制链路 + 转译层 + 规划层 MoveIt2 + 规划 HMI
ros2 launch ylr1d_bringup bringup_plan_moveit.launch.py
```

WSL 下控制器加载需 30-60s，轮询直到全部 active 再发命令：

```bash
ros2 control list_controllers    # 6 个控制器应全部 active
```

> 环境细节与 WSL 注意事项见 [CLAUDE.md](CLAUDE.md)；完整演示脚本与预期效果见 [docs/demo-guide.md](docs/demo-guide.md)。

**清场**：演示 / 测试之间可用 `stop_all.sh` 一键清理残留进程（Gazebo / 容器 / rviz2 / 规划栈等），避免干扰下一次启动。

## 四、项目规模与质量

| 维度 | 数据 |
|------|------|
| 包数 | 11（8 功能层 + 规划双包 + 测试包） |
| 关节 / 传感器 | 30 关节（4 转向 + 4 轮 + 4 躯干 + 9 左臂 + 9 右臂）/ 27 路传感器 |
| 节点形态 | 独立可执行与 composition 组件双轨（算法 / 控制 / 转译 / 仿真层） |
| 自建接口 | msg/srv/action：算法层 10 msg + 1 srv、感知层 2 msg、转译层 3 action、规划层 4 msg + 1 action |
| 自动化测试 | 14 项（Tier0/1/2 + 故障注入 + mock 端到端），结果落盘可追溯 |
| 鲁棒性 | 健康话题三层、E_STOP、单实例互斥锁、容器 respawn 看门狗、断流 / 超时保护 |

## 五、文档导航

- [CLAUDE.md](CLAUDE.md)：开发备忘、常见陷阱与工程约定（WSL 陷阱、鲁棒性编号注册表等）
- **开发手册** `docs/`（[索引](docs/README.md)）：
  - [architecture.md](docs/architecture.md)：架构设计详解
  - [api-reference.md](docs/api-reference.md)：接口速查
  - [development.md](docs/development.md)：开发方式
  - [demo-guide.md](docs/demo-guide.md)：演示脚本
- **各包 README**（功能细节与扩展指南）：
  - [ylr1d_description](src/ylr1d_description/README.md)
  - [ylr1d_plant（仿真层）](src/ylr1d_plant/README.md)
  - [ylr1d_algorithm（算法层）](src/ylr1d_algorithm/README.md)
  - [ylr1d_control（控制层）](src/ylr1d_control/README.md)
  - [ylr1d_translate（转译层）](src/ylr1d_translate/README.md)
  - [ylr1d_hmi](src/ylr1d_hmi/README.md)
  - [ylr1d_perception（感知层）](src/ylr1d_perception/README.md)
  - [ylr1d_plan_nav（规划导航）](src/ylr1d_plan/ylr1d_plan_nav/README.md)
  - [ylr1d_plan_moveit（规划机械臂）](src/ylr1d_plan/ylr1d_plan_moveit/README.md)
  - [ylr1d_bringup](src/ylr1d_bringup/README.md)
  - [ylr1d_test（功能测试）](src/ylr1d_test/README.md)