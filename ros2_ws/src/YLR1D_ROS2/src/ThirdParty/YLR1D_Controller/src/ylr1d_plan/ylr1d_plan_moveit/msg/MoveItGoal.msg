# 机械臂/躯干 MoveIt 规划目标（规划层 P4，part 路由）
# part 与转译层 ArmMove 一致：0=躯干 1=左臂 2=右臂
int8 part

# 臂（part=1/2）与躯干（part=0）：末端位姿，统一 Link_Base 系（机器人基座系；
# 2026-08-18 起不再用 Link_Body2 臂基座系）。臂末端 = Link_LeftArm7/RightArm7；
# 躯干末端 = Link_GlobalCameraSensor（躯干相机，固定挂 Link_Body4，2026-08-19 起
# torso IK tip 指向它——位姿目标 = 相机坐标系到达/对准目标）。
geometry_msgs/PoseStamped pose

# 躯干（part=0）或直接关节控制：关节目标（非空时优先于 pose）。
# 躯干 4 关节顺序：Base_to_Body1, Body1_to_Body2, Body2_to_Body3, Body3_to_Body4
float64[] joint_positions