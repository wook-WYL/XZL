# 轮子组控制器参数（alg → 展示，/ctrl/wheels/param）。
# 速度型：无整体前馈，仅逐关节 PID（joints，4 单元）。
string name                         # wheels
PidParam[] joints                   # 逐关节 PID
string[] joint_names
float64[] lower_limit
float64[] upper_limit
float64[] max_vel
float64[] max_accel
