# 内部控制参数/指令通道（决策层/hmi 与 moveit_goal_server → moveit_bridge 共用）。
# 定位：用 topic 管理各种控制参数，可扩展——新增控制只加 command 分支，不新增话题。
string command   # 现在："cancel"（取消当前目标，bridge 处理）；"set_aim_distance"（躯干瞄准期望观测距离，wrapper 处理）
string reason    # 可选说明
float64 value    # 可选数值参数（如 set_aim_distance 的距离，单位 m）