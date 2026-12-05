# 机械臂组控制器状态（left_arm / right_arm 共用类型，/ctrl/<臂>/state）。
string name                         # left_arm / right_arm
PidState whole                      # 整体前馈状态（维度=9）
PidState[] joints                   # 逐臂关节状态（7 单元）
PidState[] gripper                  # 逐夹爪状态（2 单元）
string[] joint_names
