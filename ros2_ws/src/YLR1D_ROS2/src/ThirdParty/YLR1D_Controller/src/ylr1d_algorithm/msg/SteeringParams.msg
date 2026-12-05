# 转向组控制器参数（alg → 展示，/ctrl/steering/param）。
# 位置型：整体前馈（whole，P=1）→ 逐关节 PID（joints，4 单元）。
# 限位为关节级（jointLimitFor，单一来源），数组长度 = 组内关节数，顺序与 joint_names 对齐。
string name                         # steering
PidParam whole                      # 整体前馈（P=1）
PidParam[] joints                   # 逐关节 PID
string[] joint_names                # 组内关节名（顺序与限位数组对齐）
float64[] lower_limit
float64[] upper_limit
float64[] max_vel
float64[] max_accel
