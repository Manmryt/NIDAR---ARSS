import math

WALL_HEIGHT = 2.44      # 8 ft wall height
WALL_THICKNESS = 0.08   # 8 cm thick panels

# Each wall is (x1, y1, x2, y2) in meters.
# Origin (0, 0) is the bottom-left corner of the arena.
WALLS = [
    (1, 0, 4, 0),   # Bottom wall (leaves 1m entry opening from x=0 to x=1)
    (0, 0, 0, 4),   # Left wall
    (0, 4, 4, 4),   # Top wall
    (4, 0, 4, 4),   # Right wall
    (1, 0, 1, 2),   # Inner wall creating a 1m wide entry corridor
]


def make_wall_xml(index, x1, y1, x2, y2):
    cx = (x1 + x2) / 2.0
    cy = (y1 + y2) / 2.0
    cz = WALL_HEIGHT / 2.0
    length = math.hypot(x2 - x1, y2 - y1) + WALL_THICKNESS
    yaw = math.atan2(y2 - y1, x2 - x1)

    return f"""    <model name="wall_{index}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{length:.3f} {WALL_THICKNESS} {WALL_HEIGHT}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{length:.3f} {WALL_THICKNESS} {WALL_HEIGHT}</size></box></geometry>
        </visual>
      </link>
    </model>"""


walls_block = "\n".join(make_wall_xml(i, *w) for i, w in enumerate(WALLS))

sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="mini_arena">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <pose>2 2 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>0 0 -1</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
        <visual name="vis"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></visual>
      </link>
    </model>

{walls_block}
  </world>
</sdf>
"""

with open("mini_arena.sdf", "w") as f:
    f.write(sdf)

print("Created mini_arena.sdf with", len(WALLS), "walls.")