#!/usr/bin/env python3
"""Adds a thermal camera to the stock Iris-with-lidar model and survivors/obstacles to maze.sdf.
Idempotent: safe to re-run with new positions. Makes one-time .bak backups.
Usage: python3 setup_sim.py --survivor 2 3 --survivor -4 1.5 --obstacle 0 -2
"""
import argparse, os, re, shutil

ap = argparse.ArgumentParser()
ap.add_argument('--ws', default='~/ros2_ws')
ap.add_argument('--survivor', nargs=2, type=float, action='append', metavar=('X', 'Y'))
ap.add_argument('--obstacle', nargs=2, type=float, action='append', metavar=('X', 'Y'))
a = ap.parse_args()
base = os.path.join(os.path.expanduser(a.ws), 'src/ardupilot_gz')
models = os.path.join(base, 'ardupilot_gz_description/models')
world = os.path.join(base, 'ardupilot_gz_gazebo/worlds/maze.sdf')


def backup(p):
    if not os.path.exists(p + '.bak'):
        shutil.copy(p, p + '.bak')


# 1+2) thermal camera, written INLINE into the drone model (no extra model include, so the URDF parser used by
# robot_state_publisher has nothing extra to resolve). Always regenerated from the original (.bak).
iris = os.path.join(models, 'iris_with_lidar/model.sdf')
backup(iris)
s = open(iris + '.bak').read()
block = '''
    <link name="thermal_link">
      <pose>0.1 0 0.05 0 0 0</pose>
      <inertial><mass>0.01</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>
      <sensor name="thermal_camera" type="thermal">
        <gz_frame_id>thermal_link</gz_frame_id>
        <camera>
          <horizontal_fov>1.047</horizontal_fov>
          <image><width>160</width><height>120</height></image>
          <clip><near>0.2</near><far>12</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>5</update_rate>
        <visualize>false</visualize>
        <topic>thermal/image</topic>
        <plugin filename="gz-sim-thermal-sensor-system" name="gz::sim::systems::ThermalSensor">
          <min_temp>200</min_temp>
          <max_temp>400</max_temp>
          <resolution>0.01</resolution>
        </plugin>
      </sensor>
    </link>
    <joint name="thermal_joint" type="fixed">
      <parent>base_link</parent>
      <child>thermal_link</child>
    </joint>
'''
i = s.rfind('</model>')
open(iris, 'w').write(s[:i] + block + '\n  ' + s[i:])
print('patched', iris)
# remove the old separate model from earlier versions of this script
shutil.rmtree(os.path.join(models, 'thermal_cam'), ignore_errors=True)


# 3) survivors (hot) and obstacles (cold)
def mdl(name, x, y, kind, temp):
    if kind == 'survivor':
        geo, h, col = '<cylinder><radius>0.25</radius><length>1.8</length></cylinder>', 1.8, '1 0 0 1'
    else:
        geo, h, col = '<box><size>0.5 0.5 1.2</size></box>', 1.2, '0 0 1 1'
    return f'''    <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose>
      <link name="link">
        <collision name="c"><pose>0 0 {h/2} 0 0 0</pose><geometry>{geo}</geometry></collision>
        <visual name="v"><pose>0 0 {h/2} 0 0 0</pose><geometry>{geo}</geometry>
          <material><ambient>{col}</ambient><diffuse>{col}</diffuse></material>
          <plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">
            <temperature>{temp}</temperature></plugin>
        </visual>
      </link></model>
'''


if a.survivor or a.obstacle:
    w = open(world).read()
    backup(world)
    w = re.sub(r'\s*<!-- NIDAR_BEGIN -->.*?<!-- NIDAR_END -->', '', w, flags=re.S)
    body = ''.join(mdl(f'survivor_{i}', x, y, 'survivor', 340) for i, (x, y) in enumerate(a.survivor or []))
    body += ''.join(mdl(f'obstacle_{i}', x, y, 'obstacle', 270) for i, (x, y) in enumerate(a.obstacle or []))
    j = w.rfind('</world>')
    open(world, 'w').write(w[:j] + '    <!-- NIDAR_BEGIN -->\n' + body + '    <!-- NIDAR_END -->\n  ' + w[j:])
    print('targets written to', world)

print('Now rebuild: cd ~/ros2_ws && colcon build --packages-select ardupilot_gz_description ardupilot_gz_gazebo --allow-overriding ardupilot_gz_description ardupilot_gz_gazebo')
