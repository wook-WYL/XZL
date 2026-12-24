"""电梯面板按钮布局单一来源（SDF 生成 / 纹理生成 / pressed 判定共用）。"""

# (name, label) 行优先，自上而下、左列在前（机器人面朝 +x 时左为 +y）
BUTTONS = [
    ("8", "8"), ("9", "9"),
    ("6", "6"), ("7", "7"),
    ("4", "4"), ("5", "5"),
    ("2", "2"), ("3", "3"),
    ("b1", "B1"), ("1", "1"),
    ("open", "<>"), ("close", "><"),
]
BUTTON_NAMES = [name for name, _ in BUTTONS]
# 几何参数（m）
CABINET_SIZE = (0.08, 0.35, 1.6)   # x 深度, y 宽, z 高
BUTTON_RADIUS = 0.016
BUTTON_TRAVEL = 0.003              # prismatic 行程
PRESS_THRESHOLD = 0.002            # pressed 位移阈值
PRESS_HOLD_SEC = 0.3               # pressed 持续时间
RELEASE_THRESHOLD = 0.001          # 释放阈值（迟滞）
