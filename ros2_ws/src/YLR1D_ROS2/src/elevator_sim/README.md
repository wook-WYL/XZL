# elevator_sim — 电梯按钮仿真场景（阶段2）

为「机械臂 + 深度 RGB 相机识别并按压电梯按钮」任务搭建的专用仿真场景，
建立在阶段0（ros2_control 闭环修复）与阶段1（MoveIt 轨迹控制器直连）之上。

## 内容

- `models/elevator_panel/`：面板 SDF。柜体 0.35×1.6×0.08 m，12 个按钮
  2 列 × 6 行（8/9、6/7、4/5、2/3、B1/1、开门/关门），圆柱半径 16 mm、
  凸出面板 4 mm，prismatic 关节行程 3 mm、弹簧回位。由
  `scripts/generate_panel_sdf.py` 生成，布局单一来源 `scripts/panel_layout.py`。
- `scripts/generate_textures.py`：PIL 生成按钮数字纹理 + material 脚本。
  纹理为二进制不入 Git，launch 时生成到临时模型目录。
- `worlds/elevator.world`：地面 + 轿厢后墙 + 可调顶灯（`light_intensity`）。
- `scripts/button_monitor.py`：订阅 `/elevator/joint_states`，位移 >2 mm
  持续 0.3 s 判定 pressed，发布 `/elevator/button_<name>/pressed`
  （std_msgs/Bool）。判定逻辑在 `scripts/pressed_logic.py`，可独立单测。
- `launch/elevator_sim.launch.py`：复用 plant launch 拉起 Gazebo + 机器人，
  spawn 面板并启动 monitor。参数：`panel_x`（默认 0.65，机器人原点面朝 +x，
  按钮正面约在 panel_x-0.044）、`light_intensity`、`control_mode`
  （默认 trajectory，供 MoveIt 直连）、`plant_rviz`。

## 运行

```bash
# 构建（在 sim 镜像/已装 ROS 2 Humble + Gazebo Classic 11 的环境）
colcon build --packages-select elevator_sim ylr1d_plant ylr1d_description
source install/setup.bash
ros2 launch elevator_sim elevator_sim.launch.py
```

## 验收（阶段2）

```bash
ros2 control list_controllers          # 轨迹控制器 active
ros2 topic echo /joint_states --once   # 30 关节有数据
ros2 topic echo /elevator/button_5/pressed
# 手动把按钮关节推过 2mm 并保持 0.3s（或用机械臂按压）后应变 true，
# 松开回弹后变 false。面板/光照/距离可用 launch 参数调整后复测。
```

## 单元测试（无 ROS 亦可）

```bash
python3 test/test_pressed_logic.py
python3 scripts/generate_panel_sdf.py /tmp/regen.sdf
diff /tmp/regen.sdf models/elevator_panel/model.sdf
```
