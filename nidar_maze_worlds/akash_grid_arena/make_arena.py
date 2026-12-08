CELL, T, H = 1.0, 0.1, 2.44   # cell size, wall thickness, wall height (metres)

# '#' = solid, '.' = free cell (1 m x 1 m), 'E' = entry/exit cell (left side open)
MAP = [
"######.S######",
"######..######",
"######.##.S#.S",
"####.......#..",
"####.#######.#",
"####.###.###.#",
"####.###.###.#",
"E.O.......O..#",
"####.###.###.#",
"####.###.###.#",
"####.###.###.#",
"####.O.....#..",
"######.##.S#.S",
"######..######",
"######S.######",
]
rows, cols = len(MAP), len(MAP[0])

def free(r, c):
    return 0 <= r < rows and 0 <= c < cols and MAP[r][c] != '#'

links = []
def wall(x, y, sx, sy):
    n = len(links) + 1
    links.append(f'''
    <link name="w{n}"><pose>{x} {y} {H/2} 0 0 0</pose>
      <collision name="c"><geometry><box><size>{sx} {sy} {H}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>{sx} {sy} {H}</size></box></geometry>
        <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
    </link>''')

off, L = CELL/2 + T/2, CELL + T
for r in range(rows):
    for c in range(cols):
        if not free(r, c):
            continue
        cx, cy = c*CELL, (rows-1-r)*CELL
        if not free(r-1, c): wall(cx, cy+off, L, T)          # top edge
        if not free(r+1, c): wall(cx, cy-off, L, T)          # bottom edge
        if not free(r, c+1): wall(cx+off, cy, T, L)          # right edge
        if not free(r, c-1) and MAP[r][c] != 'E': wall(cx-off, cy, T, L)  # left edge (E stays open)

ey = 0
for r in range(rows):
    if 'E' in MAP[r]:
        ey = (rows-1-r)*CELL

robot = f'''
  <model name="drone"><pose>0 {ey} 1.0 0 0 0</pose>
    <link name="base_link">
      <gravity>false</gravity>
      <inertial><mass>1.5</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.04</izz></inertia></inertial>
      <collision name="c"><geometry><box><size>0.35 0.35 0.1</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>0.35 0.35 0.1</size></box></geometry>
        <material><ambient>0.1 0.3 0.9 1</ambient><diffuse>0.1 0.3 0.9 1</diffuse></material></visual>
    </link>
    <link name="lidar_link"><pose>0 0 0.1 0 0 0</pose>
      <gravity>false</gravity>
      <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz></inertia></inertial>
      <visual name="v"><geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
      <sensor name="lidar" type="gpu_lidar">
        <topic>scan</topic><update_rate>10</update_rate><always_on>true</always_on>
        <gz_frame_id>lidar_link</gz_frame_id>
        <lidar>
          <scan><horizontal><samples>360</samples><resolution>1</resolution>
            <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
          <range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_joint" type="fixed"><parent>base_link</parent><child>lidar_link</child></joint>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>30</odom_publish_frequency>
      <dimensions>2</dimensions><tf_topic>/tf</tf_topic>
    </plugin>
  </model>'''

props = ""
for r in range(rows):
    for c in range(cols):
        ch = MAP[r][c]
        cx, cy = c*CELL, (rows-1-r)*CELL
        if ch == 'S':
            props += f'''
  <model name="survivor_{r}_{c}"><static>true</static><pose>{cx} {cy} 0.85 0 0 0</pose><link name="l">
    <collision name="c"><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry></collision>
    <visual name="v"><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry>
      <material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual></link></model>'''
        if ch == 'O':
            props += f'''
  <model name="obstacle_{r}_{c}"><static>true</static><pose>{cx} {cy+0.3} 0.75 0 0 0</pose><link name="l">
    <collision name="c"><geometry><box><size>0.25 0.25 1.5</size></box></geometry></collision>
    <visual name="v"><geometry><box><size>0.25 0.25 1.5</size></box></geometry>
      <material><ambient>1.0 0.5 0.0 1</ambient><diffuse>1.0 0.5 0.0 1</diffuse></material></visual></link></model>'''

sdf = f'''<?xml version="1.0"?>
<sdf version="1.9">
<world name="arena">
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <light type="directional" name="sun"><direction>-0.5 0.3 -1</direction><diffuse>1 1 1 1</diffuse><cast_shadows>false</cast_shadows></light>
  <model name="ground"><static>true</static><link name="l">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
      <material><ambient>0.4 0.4 0.4 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual></link></model>
  <model name="walls"><static>true</static>{"".join(links)}
  </model>{props}{robot}
</world>
</sdf>'''
open("arena.sdf", "w").write(sdf)
print(f"Arena {cols*CELL:.0f} m x {rows*CELL:.0f} m, {len(links)} wall pieces -> arena.sdf")
