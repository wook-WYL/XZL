# 内部执行结果（moveit_bridge → moveit_goal_server；action 结果由 wrapper 映射给客户端）
int8 kind       # 0=臂/躯干段；1=夹爪段
bool success
string message