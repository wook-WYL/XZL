"""sanitize_robot_description 单元测试（阶段0 回归）。

可直接运行：python3 test_xacro_utils.py（需 PyYAML；无 ROS 依赖）。
验证净化后的 URDF 作为 YAML plain scalar 可原样往返——这正是
gazebo_ros2_control 插件内部 --param robot_description:=<URDF>
注入时 rcl 对参数值的解析方式。
"""

import os
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from xacro_utils import sanitize_robot_description  # noqa: E402

SAMPLE = """<?xml version="1.0" ?>
<robot name="demo">
  <!-- Contents: links, joints -->
  <link name="base"/>
  <!-- note: colon-space inside comment breaks YAML -->
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="tip"/>
  </joint>
  <link name="tip"/>
</robot>
"""


def test_sanitize():
    out = sanitize_robot_description(SAMPLE)
    assert "<!--" not in out
    assert "\n" not in out
    assert ": " not in out
    root = ET.fromstring(out)
    assert root.tag == "robot"
    assert len(root.findall("joint")) == 1
    assert len(root.findall("link")) == 2
    try:
        import yaml
    except ImportError:
        print("SKIP yaml round-trip (PyYAML not available)")
        return
    # 未净化版本应复现解析失败（与插件报错同因）
    try:
        yaml.safe_load(SAMPLE)
        raise AssertionError("raw URDF unexpectedly parsed as YAML scalar")
    except yaml.YAMLError:
        pass
    assert yaml.safe_load(out) == out


if __name__ == "__main__":
    test_sanitize()
    print("test_xacro_utils: PASS")
