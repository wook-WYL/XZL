# 机械臂组控制器参数（left_arm / right_arm 共用类型，name 字段区分）。
# 位置型：整体前馈（whole，P=1）→ 逐臂关节 PID（joints，7 单元）+ 逐夹爪 PID（gripper，2 单元）。
# 限位为关节级（jointLimitFor），数组长度 = 组内全部关节数（joints+gripper=9），与 joint_names 对齐。
string name                         # left_arm / right_arm
PidParam whole                      # 整体前馈（P=1）
PidParam[] joints                   # 逐臂关节 PID
PidParam[] gripper                  # 逐夹爪 PID
string[] joint_names                # 全部关节名（9，顺序与限位数组对齐）
float64[] lower_limit
float64[] upper_limit
float64[] max_vel
float64[] max_accel
