# =============================================================================
# 机器人状态消息
# 用途：设备/任务层向监控端上报整机状态；巡检任务开始前、运行中、异常时均会发布。
# 设计原则：字段只放"第一阶段真实需要"的量，避免过早定义无法填充的字段。
# =============================================================================
std_msgs/Header header

# 工作模式常量（与 srv/SetWorkMode.srv 保持一致，新增模式时两处同步修改）
uint8 MODE_IDLE=0        # 空闲待命
uint8 MODE_PATROL=1      # 巡检执行中
uint8 MODE_CHARGING=2    # 充电中
uint8 MODE_ESTOP=3       # 急停状态
uint8 MODE_MANUAL=4      # 手动/遥控模式

# 当前工作模式，取值见上方常量
uint8 mode 0

# 电池信息（48V 25Ah 电池组，具体标定在硬件层完成，此处只透传）
float32 battery_voltage 0.0      # 单位 V
float32 battery_percent 0.0      # 0~100

# 计算单元温度（树莓派 5 部署时可来自 /sys/class/thermal，现阶段由软件模拟）
float32 cpu_temperature 0.0      # 单位 ℃

# 安全状态：true 表示急停被触发（注意：本机急停为纯硬件回路，此字段为软件侧镜像）
bool emergency_stop false

# 人类可读的附加说明（异常原因、当前任务 ID 等）
string detail ""
