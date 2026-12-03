"""robot_demo 包：第一阶段用于验证 ROS 2 通信链路的示例节点集合。

包含：
    * status_node      —— 发布 /robot/status，提供 /robot/set_mode 服务
    * status_listener  —— 订阅状态并周期性打印摘要
    * selftest         —— 无人值守在线自检（退出码 0/1）

说明：本包不是业务代码，是可复现的"链路探针"。真实业务包（设备层/导航层/任务层）
接入后，仍保留本包用于回归验证。
"""
