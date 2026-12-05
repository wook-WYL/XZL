# 单个 PID 控制器的状态（按通道定维，数组自带长度）。
# integral/prev_error 维度 = 控制器当前输入通道数（whole=部位关节数、joints/gripper 逐单元=1）。
float64[] integral
float64[] prev_error
