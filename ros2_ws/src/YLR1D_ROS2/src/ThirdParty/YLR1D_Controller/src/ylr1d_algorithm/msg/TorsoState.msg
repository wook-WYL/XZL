# 躯干组控制器状态（alg → 展示，/ctrl/torso/state）。
string name                         # torso
PidState whole                      # 整体前馈状态
PidState[] joints                   # 逐关节状态
string[] joint_names
