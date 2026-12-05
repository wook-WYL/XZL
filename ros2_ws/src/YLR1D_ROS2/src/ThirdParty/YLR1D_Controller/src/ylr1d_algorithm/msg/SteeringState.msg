# 转向组控制器状态（alg → 展示，/ctrl/steering/state）。
# 结构同 SteeringParams，但为状态（integral/prev_error）；whole 维度=4、joints 逐单元=1。
string name                         # steering
PidState whole                      # 整体前馈状态
PidState[] joints                   # 逐关节状态
string[] joint_names
