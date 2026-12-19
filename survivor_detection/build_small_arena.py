#!/usr/bin/env python3
import glob, os
import xml.etree.ElementTree as ET

search_paths = ['/tmp/maze_arena_orig_backup.sdf']
search_paths += glob.glob(os.path.expanduser('~/drone_lidar_ws/src/**/maze_arena.sdf'), recursive=True)
search_paths += glob.glob(os.path.expanduser('~/ros2_ws/src/**/maze_arena.sdf'), recursive=True)
search_paths += glob.glob(os.path.expanduser('~/drone_lidar_ws/install/**/maze_arena.sdf'), recursive=True)

orig_sdf = None
for p in search_paths:
    if os.path.isfile(p):
        with open(p, 'r') as f:
            txt = f.read()
        if 'survivor_wallhug' not in txt:
            orig_sdf = p
            break

if orig_sdf is None:
    raise SystemExit('ERROR: Could not find original unmodified maze_arena.sdf.')

tree = ET.parse(orig_sdf)
root = tree.getroot()
world = root.find('world')
if world is None:
    raise SystemExit(f'ERROR: No <world> tag found in {orig_sdf}')

for child in list(world):
    if child.tag == 'model' and child.attrib.get('name') != 'ground_plane':
        world.remove(child)

walls = [
    ('south_corridor_end', 4.73, -9.28, 1.82, 0.16),
    ('corridor_west_wall', 3.90, -7.44, 0.16, 3.68),
    ('corridor_east_wall', 5.56, -7.44, 0.16, 3.68),
    ('north_main_wall',    4.73, -3.67, 6.82, 0.16),
    ('west_outer_wall',    1.40, -5.00, 0.16, 2.82),
    ('west_south_wall',    2.65, -6.33, 2.66, 0.16),
    ('west_door_jamb_n',   3.90, -4.075, 0.16, 0.65),
    ('east_outer_wall',    8.06, -5.00, 0.16, 2.82),
    ('east_south_wall',    6.81, -6.33, 2.66, 0.16),
    ('east_door_jamb_n',   5.56, -4.075, 0.16, 0.65),
]

wall_links = []
for name, x, y, sx, sy in walls:
    wall_links.append(f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} 1.10 0 0 0</pose>
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} 2.20</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{sx:.3f} {sy:.3f} 2.20</size></box></geometry>
          <material><ambient>0.65 0.65 0.68 1</ambient><diffuse>0.75 0.75 0.78 1</diffuse></material>
        </visual>
      </link>""")

def lying_survivor(name, x, y, yaw=0.0):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.3f}</pose>
      <link name="body">
        <collision name="torso_c"><pose>0.05 0 0.16 0 1.5708 0</pose><geometry><cylinder><radius>0.16</radius><length>0.65</length></cylinder></geometry></collision>
        <visual name="torso_v"><pose>0.05 0 0.16 0 1.5708 0</pose><geometry><cylinder><radius>0.16</radius><length>0.65</length></cylinder></geometry><material><ambient>0.9 0.3 0.05 1</ambient><diffuse>1.0 0.4 0.1 1</diffuse></material></visual>
        <collision name="head_c"><pose>0.48 0 0.14 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry></collision>
        <visual name="head_v"><pose>0.48 0 0.14 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry><material><ambient>0.95 0.75 0.6 1</ambient><diffuse>0.95 0.75 0.6 1</diffuse></material></visual>
        <collision name="legs_c"><pose>-0.48 0 0.12 0 1.5708 0</pose><geometry><cylinder><radius>0.11</radius><length>0.65</length></cylinder></geometry></collision>
        <visual name="legs_v"><pose>-0.48 0 0.12 0 1.5708 0</pose><geometry><cylinder><radius>0.11</radius><length>0.65</length></cylinder></geometry><material><ambient>0.15 0.25 0.6 1</ambient><diffuse>0.2 0.35 0.75 1</diffuse></material></visual>
      </link>
    </model>"""

def sitting_survivor(name, x, y):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="body">
        <collision name="base_c"><pose>0 0 0.15 0 0 0</pose><geometry><box><size>0.48 0.44 0.30</size></box></geometry></collision>
        <visual name="base_v"><pose>0 0 0.15 0 0 0</pose><geometry><box><size>0.48 0.44 0.30</size></box></geometry><material><ambient>0.15 0.25 0.6 1</ambient><diffuse>0.2 0.35 0.75 1</diffuse></material></visual>
        <collision name="torso_c"><pose>0 0 0.50 0 0 0</pose><geometry><cylinder><radius>0.18</radius><length>0.46</length></cylinder></geometry></collision>
        <visual name="torso_v"><pose>0 0 0.50 0 0 0</pose><geometry><cylinder><radius>0.18</radius><length>0.46</length></cylinder></geometry><material><ambient>0.9 0.3 0.05 1</ambient><diffuse>1.0 0.4 0.1 1</diffuse></material></visual>
        <collision name="head_c"><pose>0 0 0.80 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry></collision>
        <visual name="head_v"><pose>0 0 0.80 0 0 0</pose><geometry><sphere><radius>0.12</radius></sphere></geometry><material><ambient>0.95 0.75 0.6 1</ambient><diffuse>0.95 0.75 0.6 1</diffuse></material></visual>
      </link>
    </model>"""

models_xml = [
    f'<model name="maze_walls"><static>true</static>{"".join(wall_links)}</model>',
    lying_survivor('survivor_junction', 4.73, -4.35, 0.0),
    lying_survivor('survivor_center',   2.65, -5.50, 0.0),
    lying_survivor('survivor_wallhug',  2.65, -4.12, 0.0),
    sitting_survivor('survivor_sitting', 6.85, -5.45),
    """<model name="decoy_flat_panel">
      <static>true</static>
      <pose>6.85 -4.25 0.35 0 0 0</pose>
      <link name="panel">
        <collision name="c"><geometry><box><size>0.90 0.04 0.70</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>0.90 0.04 0.70</size></box></geometry>
          <material><ambient>0.1 0.35 0.85 1</ambient><diffuse>0.15 0.45 0.95 1</diffuse></material>
        </visual>
      </link>
    </model>""",
]

for m in models_xml:
    world.append(ET.fromstring(m))

ET.indent(tree, space='  ')
out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'small_test_arena.sdf')
tree.write(out_path, encoding='utf-8', xml_declaration=True)
print(f'Cloned from {orig_sdf} -> {out_path}')
