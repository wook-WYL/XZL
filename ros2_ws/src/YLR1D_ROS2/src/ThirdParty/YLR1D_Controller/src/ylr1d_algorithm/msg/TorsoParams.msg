# 躯干组控制器参数（alg → 展示，/ctrl/torso/param）。
# 位置型：整体前馈（whole，P=1）→ 逐关节 PID（joints，4 单元）。
string name                         # torso
PidParam whole                      # 整体前馈（P=1）
PidParam[] joints                   # 逐关节 PID
string[] joint_names
float64[] lower_limit
float64[] upper_limit
float64[] max_vel
float64[] max_accel
