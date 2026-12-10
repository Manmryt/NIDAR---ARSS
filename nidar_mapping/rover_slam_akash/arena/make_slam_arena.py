import math, os

# ===== CHANGE THESE TO MATCH THE RULEBOOK =====
CELL = 1.0            # one grid square (m)
COLS = 13             # x direction (squares)
ROWS = 9              # y direction (squares)
START = (0.8, 4.5)    # rover start (x, y)
# ===============================================

W, H = COLS * CELL, ROWS * CELL
T, WH = 0.1, 2.0

def box(name, x, y, z, yaw, sx, sy, sz, rgb, collide=True):
    pose = f"{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}"
    geom = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    mat = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
    s = f'<visual name="{name}_v"><pose>{pose}</pose>{geom}{mat}</visual>\n'
    if collide:
        s += f'<collision name="{name}_c"><pose>{pose}</pose>{geom}</collision>\n'
    return s

def cyl(name, x, y, r, h, rgb):
    pose = f"{x} {y} {h/2} 0 0 0"
    geom = f"<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>"
    mat = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
    return (f'<visual name="{name}_v"><pose>{pose}</pose>{geom}{mat}</visual>\n'
            f'<collision name="{name}_c"><pose>{pose}</pose>{geom}</collision>\n')

# ---- walls: (x1, y1, x2, y2) in metres ----
walls = []
walls += [(0, 0, W, 0), (W, 0, W, H), (W, H, 0, H), (0, H, 0, 0)]
doors = [(1.5, 2.5), (6.0, 7.0), (10.5, 11.5)]
for y in (3.5, 5.5):
    prev = 0
    for a, b in doors:
        walls.append((prev, y, a, y)); prev = b
    walls.append((prev, y, W, y))
for x in (4.0, 9.0):
    walls.append((x, 5.5, x, H)); walls.append((x, 0, x, 3.5))

wall_xml = ""
for i, (x1, y1, x2, y2) in enumerate(walls):
    L = math.hypot(x2 - x1, y2 - y1) + T
    wall_xml += box(f"w{i}", (x1 + x2) / 2, (y1 + y2) / 2, WH / 2,
                    math.atan2(y2 - y1, x2 - x1), L, T, WH, "0.75 0.75 0.78")

grid_xml = ""
for i in range(COLS + 1):
    grid_xml += box(f"gx{i}", i * CELL, H / 2, 0.002, 0, 0.03, H, 0.004, "0.1 0.1 0.1", False)
for j in range(ROWS + 1):
    grid_xml += box(f"gy{j}", W / 2, j * CELL, 0.002, 0, W, 0.03, 0.004, "0.1 0.1 0.1", False)

survivors = {"S1": (2.0, 7.5), "S2": (6.5, 7.5), "S3": (11.0, 7.5),
             "S4": (2.0, 1.5), "S5": (6.5, 1.5), "S6": (11.0, 1.5)}
obstacles = [(3.0, 4.5), (10.0, 4.8)]

obj_xml = ""
for n, (x, y) in survivors.items():
    obj_xml += cyl(n, x, y, 0.15, 1.0, "0.9 0.1 0.1")
for i, (x, y) in enumerate(obstacles):
    obj_xml += box(f"obs{i}", x, y, 0.25, 0, 0.5, 0.5, 0.5, "1.0 0.5 0.0")

sx, sy = START
rover = f"""
<model name="rover">
  <pose>{sx} {sy} 0 0 0 0</pose>
  <link name="base_link">
    <pose>0 0 0.1 0 0 0</pose>
    <inertial><mass>5</mass><inertia><ixx>0.05</ixx><iyy>0.08</iyy><izz>0.1</izz></inertia></inertial>
    <visual name="v"><geometry><box><size>0.4 0.3 0.12</size></box></geometry>
      <material><ambient>0.1 0.3 0.8 1</ambient><diffuse>0.1 0.3 0.8 1</diffuse></material></visual>
    <collision name="c"><geometry><box><size>0.4 0.3 0.12</size></box></geometry></collision>
  </link>
  <link name="left_wheel">
    <pose relative_to="base_link">0 0.17 -0.05 -1.5707 0 0</pose>
    <inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
    <visual name="v"><geometry><cylinder><radius>0.05</radius><length>0.04</length></cylinder></geometry></visual>
    <collision name="c"><geometry><cylinder><radius>0.05</radius><length>0.04</length></cylinder></geometry></collision>
  </link>
  <link name="right_wheel">
    <pose relative_to="base_link">0 -0.17 -0.05 -1.5707 0 0</pose>
    <inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
    <visual name="v"><geometry><cylinder><radius>0.05</radius><length>0.04</length></cylinder></geometry></visual>
    <collision name="c"><geometry><cylinder><radius>0.05</radius><length>0.04</length></cylinder></geometry></collision>
  </link>
  <link name="caster">
    <pose relative_to="base_link">-0.15 0 -0.05 0 0 0</pose>
    <inertial><mass>0.2</mass><inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia></inertial>
    <visual name="v"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual>
    <collision name="c"><geometry><sphere><radius>0.05</radius></sphere></geometry>
      <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
  </link>
  <link name="lidar_link">
    <pose relative_to="base_link">0.1 0 0.12 0 0 0</pose>
    <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz></inertia></inertial>
    <visual name="v"><geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry>
      <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
    <sensor name="lidar" type="gpu_lidar">
      <topic>scan</topic>
      <update_rate>10</update_rate>
      <always_on>true</always_on>
      <visualize>false</visualize>
      <gz_frame_id>lidar_link</gz_frame_id>
      <lidar>
        <scan><horizontal><samples>720</samples><resolution>1</resolution>
          <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
        <range><min>0.12</min><max>12.0</max><resolution>0.01</resolution></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
      </lidar>
    </sensor>
  </link>
  <joint name="left_wheel_joint" type="revolute"><parent>base_link</parent><child>left_wheel</child>
    <axis><xyz>0 0 1</xyz></axis></joint>
  <joint name="right_wheel_joint" type="revolute"><parent>base_link</parent><child>right_wheel</child>
    <axis><xyz>0 0 1</xyz></axis></joint>
  <joint name="caster_joint" type="fixed"><parent>base_link</parent><child>caster</child></joint>
  <joint name="lidar_joint" type="fixed"><parent>base_link</parent><child>lidar_link</child></joint>
  <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
    <left_joint>left_wheel_joint</left_joint>
    <right_joint>right_wheel_joint</right_joint>
    <wheel_separation>0.34</wheel_separation>
    <wheel_radius>0.05</wheel_radius>
    <odom_publish_frequency>30</odom_publish_frequency>
    <topic>cmd_vel</topic>
    <odom_topic>odom</odom_topic>
    <tf_topic>tf</tf_topic>
    <frame_id>odom</frame_id>
    <child_frame_id>base_link</child_frame_id>
    <max_linear_velocity>1.0</max_linear_velocity>
    <max_angular_velocity>1.5</max_angular_velocity>
  </plugin>
</model>
"""

world = f"""<?xml version="1.0"?>
<sdf version="1.9">
<world name="nidar_arena">
  <physics name="p" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>6 4 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction></light>
  <model name="ground"><static>true</static><link name="l">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
      <material><ambient>0.92 0.92 0.92 1</ambient><diffuse>0.92 0.92 0.92 1</diffuse></material></visual>
  </link></model>
  <model name="grid"><static>true</static><link name="l">
{grid_xml}  </link></model>
  <model name="walls"><static>true</static><link name="l">
{wall_xml}  </link></model>
  <model name="objects"><static>true</static><link name="l">
{obj_xml}  </link></model>
{rover}
</world>
</sdf>
"""

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "slam_arena.sdf")
open(out, "w").write(world)
print("written:", out)
