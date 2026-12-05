# 单个 PID 控制器的标量参数（映射算法层 PidLaw::Params）。
# 与 PidState 配套：Params 为参数、State 为状态；所属控制器（whole/joints/gripper）
# 由所在部位消息的字段名表达，部位内控制器名见 ylr1d_description/config/joint_config.hpp。
float64 kp
float64 ki
float64 kd
float64 output_limit    # 输出限幅；<=0 不限幅
