# 网络与 DDS 设计

> 第一阶段目标：**各自容器内部 ROS 2 通信正常**。
> 跨主机 DDS（Windows ↔ 树莓派）**明确不做实现**，但本文给出可执行的扩展预案，
> 避免后续改网络拓扑时推翻现有配置。

---

> [!warning] 文档时效性（2026-12-05）
> 本文写于「演示包」时期（`robot_interfaces` / `robot_bringup` / `robot_demo`）。
> 这三个包已在接入真机包 `YLR1D_ROS2` 时删除，文中相关命令与接口**已失效**；
> 过时段落已用 HTML 注释包裹（渲染时隐藏）。
> 最新开发流程见 **[开发手册](开发手册.md)**。
## 一、涉及的四层网络

```
┌─────────────── Windows 11 ───────────────┐
│  编辑器 / 终端                             │
│      │                                     │
│  ┌───▼─────────────┐   Docker Desktop VM   │
│  │ WSL2 (Ubuntu)   │◄──── docker CLI ──────┤
│  │  ┌───────────┐  │                       │
│  │  │ 容器(dev)  │  │  bridge: 172.x.y.0/16 │
│  │  └───────────┘  │                       │
│  └─────────────────┘                       │
│         │ Windows 宿主网卡（10.76.85.96）  │
└─────────┼─────────────────────────────────┘
          │  （第一阶段不要求跨主机 DDS）
┌─────────▼─────────────┐
│ 树莓派 5（host 网络）  │
│  容器(runtime) 与宿主  │
│  共享网络命名空间      │
└───────────────────────┘
```

差异点与结论：

| 层 | 差异 | 对本项目的影响 | 处理 |
|---|---|---|---|
| WSL2 | 默认 NAT，IP 与 Windows 不同 | WSL 内跑 ROS 节点与 Windows 侧不互通 | 第一阶段不在 Windows 原生跑 ROS，统一在容器内 |
| Docker bridge（dev） | 容器有独立 IP，经 NAT 出网 | 容器间可互通；对宿主/局域网默认不可发现 | 开发阶段只要求容器内通信，够用 |
| Docker host（runtime） | 容器直接用宿主网络栈 | 组播、发现报文可直达局域网，最适合机器人 | 树莓派运行容器用 `network_mode: host` |
| 局域网 | 未来经工业路由器同时有无线/有线 | 多网卡会导致 DDS 选错网卡 | 见第五节预案 |

---

## 二、ROS 2 DDS 关键机制（与本项目相关的最小集）

1. **默认中间件**：Humble 默认 `rmw_fastrtps_cpp`（eProsima Fast DDS），本项目显式写死，
   便于后续与 CycloneDDS 做对比实验，也避免不同机器默认值不一致。
2. **域（Domain）**：`ROS_DOMAIN_ID` 决定发现空间。不同域之间**完全隔离**，是避免与实验室
   其他 ROS 2 设备"串台"的最简单手段。本项目默认 `30`。
3. **发现方式**：默认使用**UDP 组播**（239.255.0.1:7400 一带）做初始发现，之后转为单播。
   组播被路由器/防火墙拦截时，表现为"话题能建、但收不到对方数据"。
4. **`ROS_LOCALHOST_ONLY=1`**：强制只用回环，彻底隔离，但跨主机不可用。本项目默认 `0`。

---

## 三、当前配置（已实现）

| 配置项 | 开发模式（dev 容器） | 运行模式（树莓派） | 理由 |
|---|---|---|---|
| 网络模式 | 自定义 bridge `robot-ros2-dev-net` | `host` | dev 不占宿主端口；runtime 为后续组播/跨主机留路 |
| `ROS_DOMAIN_ID` | 30（`.env` 可改） | 30 | 两端一致，避免"明明启动了却收不到" |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | 同 | 显式固定 |
| `ROS_LOCALHOST_ONLY` | 0 | 0 | 预留跨主机能力 |
| 服务端口 | 无 | 无 | 第一阶段没有 Web/TCP 对外服务 |

统一由 `docker/.env` 与两份 compose 注入，脚本不重复定义：

```bash
# docker/.env（从 .env.example 复制）
ROS_DOMAIN_ID=30
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ROS_LOCALHOST_ONLY=0
```

**为什么运行模式用 host 网络**：

- ROS 2 的发现依赖组播，bridge 网络的 NAT 会让"机器人主动发现外部监视器"变得不可靠；
- 机器人场景常见需求是"车上容器 ←→ 上位机 RViz2"，host 网络是最省事的方案；
- 代价是不能用 `ports:` 映射（本项目也没有对外 HTTP 服务），且容器与宿主共享端口，需要避免端口冲突。

**为什么开发模式不用 host**：Windows 上 host 网络实际绑定在 Docker Desktop 的 VM 网卡，
行为与 Linux 宿主不同，容易产生误导；开发阶段只需要容器内通信，bridge 更干净。

---

## 四、本阶段如何验证通信正常

<!-- 已过时（演示包已删除，以下以 /robot/status 为例）：
```bash
# 1) 容器内节点数与话题
scripts/status.sh

# 2) 端到端自检（推荐，带退出码）
scripts/smoke-test.sh

# 3) 手工确认频率
docker compose -f docker/docker-compose.yml exec runtime \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /robot/status'

# 4) 手工确认服务
docker compose -f docker/docker-compose.yml exec runtime \
  bash -c 'source /opt/ros/humble/setup.bash && ros2 service list | grep set_mode'
```

已过时内容结束 -->
预期结果（实测）：`/robot/status` 稳定 2.00 Hz，`/robot/set_mode` 存在且可调用，
自检脚本退出码 0。

---

## 五、跨主机 DDS 扩展预案（**未实现，勿提前启用**）

当 Windows 上的 RViz2 需要直接看树莓派的实时数据时，按以下顺序排查与配置：

### 5.1 前置条件

1. 两端 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 完全一致；
2. 两端在同一二层网段，或路由器允许 UDP 组播；
3. 树莓派容器使用 `host` 网络（已默认）；
4. 关闭 Windows 防火墙对 UDP 7400 一带的拦截（仅调试期）。

### 5.2 方案 A：组播直连（最简单，先试这个）

```bash
# 树莓派侧
ros2 multicast receive
# Windows 侧（WSL 或容器内）
ros2 multicast send
```

若能收发，直接 `ROS_LOCALHOST_ONLY=0` 即可互通。注意 Windows 侧容器需使用
`network_mode: host` 或 WSL2 镜像网络模式，否则发现报文出不了 Docker VM。

### 5.3 方案 B：单播发现（组播被拦截时）

Fast DDS 支持通过 XML 配置初始对端（initial peers），把对方 IP 写死：

```xml
<!-- fastdds_peers.xml 片段 -->
<participant profile_name="peer">
  <rtps>
    <builtin>
      <initialPeersList>
        <locator><udpv4><address>192.168.10.20</address></udpv4></locator>
      </initialPeersList>
    </builtin>
  </rtps>
</participant>
```

配合 `FASTRTPS_DEFAULT_PROFILES_FILE=/path/fastdds_peers.xml` 使用。
该方式不需要组播，适合工业路由器只放行单播的场景。

### 5.4 方案 C：Discovery Server（设备数量多时）

Fast DDS 的 Discovery Server 模式把发现集中到一台服务器（可放在树莓派），
大幅降低 N 台设备全互联的组播风暴。Humble 支持良好，但配置复杂度最高，
建议设备数 > 5 台后再考虑。

### 5.5 工业路由器组网时的注意事项

| 风险 | 表现 | 处理 |
|---|---|---|
| 双网卡（有线+无线） | DDS 选错网卡，时通时不通 | 用 `initialPeersList` 指定 IP，或系统层调整路由优先级 |
| AP 隔离 / 客户端隔离 | 设备互相 ping 不通 | 关闭该功能 |
| 组播转单播（IGMP snooping） | 只在部分设备间通信 | 关闭 snooping 或改方案 B |
| MTU 不一致 | 大消息（图像）传输异常 | 统一 MTU，或改用压缩话题 |

---

## 六、端口与防火墙清单

| 用途 | 协议/端口 | 何时需要 |
|---|---|---|
| DDS 发现 | UDP 7400（默认） | 跨主机通信时 |
| DDS 用户数据 | UDP 动态端口（默认 7410+） | 跨主机通信时 |
| SSH 管理 | TCP 22 | 一直需要（树莓派运维） |
| Git | TCP 22 或 443 | 部署时 |
| 容器内 ROS 2 | 不出容器 | 单机阶段无需开放 |

> 安全提醒：ROS 2 默认**没有认证与加密**（SROS2 未启用）。跨主机调试期间，
> 不要把 DDS 端口暴露到不可信网络。

---

## 七、结语

- 第一阶段：容器内通信已实测正常（见 [00_实施进度.md](00_实施进度.md)）。
- 跨主机：本文只给预案，**未做任何实现或验证**；相关结论在设备与网络就绪后补齐，
  并同步更新 [09_未验证项与已知问题.md](09_未验证项与已知问题.md)。
