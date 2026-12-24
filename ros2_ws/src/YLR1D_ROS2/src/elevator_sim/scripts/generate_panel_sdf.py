#!/usr/bin/env python3
"""生成 models/elevator_panel/model.sdf（按钮布局见 panel_layout.py）。"""
labels=[("8","8"),("9","9"),("6","6"),("7","7"),("4","4"),("5","5"),("2","2"),("3","3"),("b1","B1"),("1","1"),("open","◁▷"),("close","▷◁")]
# rows top->bottom, cols left/right (y +0.07 / -0.07 from robot view facing +x: left is +y)
parts=['''<?xml version="1.0"?>
<!-- 电梯按钮面板模型（阶段2）。由 scripts/generate_panel_sdf.py 生成，勿手改。
     坐标系：面板正面朝 -x（机器人位于原点、面朝 +x），按钮按压方向 +x，
     prismatic 行程 0..0.003 m，弹簧回位。pressed 判定见 button_monitor。 -->
<sdf version="1.6">
  <model name="elevator_panel">
    <link name="cabinet">
      <pose>0 0 0.8 0 0 0</pose>
      <inertial><mass>10</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>
      <visual name="cabinet_visual">
        <geometry><box><size>0.08 0.35 1.6</size></box></geometry>
        <material><ambient>0.55 0.57 0.6 1</ambient><diffuse>0.7 0.72 0.75 1</diffuse><specular>0.9 0.9 0.9 1</specular></material>
      </visual>
      <collision name="cabinet_collision">
        <geometry><box><size>0.08 0.35 1.6</size></box></geometry>
        <surface><friction><ode><mu>0.5</mu><mu2>0.5</mu2></ode></friction></surface>
      </collision>
    </link>
    <joint name="cabinet_fixed" type="fixed">
      <parent>world</parent><child>cabinet</child>
    </joint>''']
for i,(name,label) in enumerate(labels):
    row,col=divmod(i,2)
    y=0.07 if col==0 else -0.07
    z=1.35-row*0.11
    parts.append(f'''
    <link name="button_{name}">
      <pose>-0.039 {y} {z} 0 0 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-6</iyy><iyz>0</iyz><izz>1e-6</izz></inertia></inertial>
      <visual name="button_visual">
        <pose>0 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.016</radius><length>0.01</length></cylinder></geometry>
        <material><ambient>0.25 0.25 0.28 1</ambient><diffuse>0.35 0.35 0.4 1</diffuse><specular>0.8 0.8 0.8 1</specular></material>
      </visual>
      <visual name="label_visual">
        <pose>-0.0052 0 0 0 -1.5708 0</pose>
        <geometry><plane><size>0.028 0.028</size></plane></geometry>
        <material>
          <script><uri>model://elevator_panel/materials/scripts</uri><name>Elevator/Button_{name}</name></script>
        </material>
      </visual>
      <collision name="button_collision">
        <pose>0 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.016</radius><length>0.01</length></cylinder></geometry>
        <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
        <contact><ode><kp>100000</kp><kd>100</kd></ode></contact></surface>
      </collision>
    </link>
    <joint name="joint_button_{name}" type="prismatic">
      <parent>cabinet</parent><child>button_{name}</child>
      <axis><xyz>1 0 0</xyz>
        <limit><lower>0</lower><upper>0.003</upper><effort>10</effort><velocity>0.1</velocity></limit>
        <dynamics><damping>0.5</damping><friction>0.01</friction>
        <spring_stiffness>200</spring_stiffness><spring_reference>0</spring_reference></dynamics>
      </axis>
    </joint>''')
parts.append('''
    <plugin name="elevator_joint_state" filename="libgazebo_ros_joint_state_publisher.so">
      <ros><namespace>/elevator</namespace><remapping>joint_states:=joint_states</remapping></ros>
      <update_rate>50</update_rate>
    </plugin>
  </model>
</sdf>
''')
import os,sys
out=sys.argv[1] if len(sys.argv)>1 else os.path.join(os.path.dirname(__file__),"..","models","elevator_panel","model.sdf")
open(out,"w").write("\n".join(parts))
print("sdf bytes", sum(len(p) for p in parts))
