# 感知层关节状态估计 —— 一组部位
# 组名与关节名顺序对齐 ylr1d_description/config/joint_config.hpp（kJointGroups）。
string group_name        # steering / wheels / torso / left_arm / right_arm
string[] joint_names     # 组内关节名
float64[] position       # 位置（rad 或 m）
float64[] velocity       # 速度（rad/s 或 m/s）
float64[] acceleration   # 加速度（rad/s^2 或 m/s^2）
