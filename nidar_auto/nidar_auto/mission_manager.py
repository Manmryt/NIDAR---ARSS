"""Autonomous mission: WAIT_READY -> GUIDED -> ARM -> TAKEOFF -> EXPLORE -> RETURN -> LAND -> SAVE -> DONE."""
import json
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, BatteryState
from geometry_msgs.msg import TwistStamped, PoseStamped
from std_msgs.msg import Bool
from ardupilot_msgs.srv import ModeSwitch, Takeoff
try:
    from ardupilot_msgs.srv import ArmMotors as ArmMotor  # name in recent ardupilot_msgs
except ImportError:
    from ardupilot_msgs.srv import ArmMotor
import tf2_ros

GUIDED, LAND = 4, 9  # ArduCopter mode numbers


class Mission(Node):
    def __init__(self):
        super().__init__('mission_manager')
        for k, v in dict(alt=1.0, enter_dist=1.5, enter_speed=0.3, explore_timeout=900.0, return_timeout=150.0, batt_return=0.25,
                         output_dir='~/nidar_out', ap_prefix='/ap').items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value
        self.out = os.path.expanduser(self.P('output_dir'))
        os.makedirs(self.out, exist_ok=True)
        self.state, self.t_state = 'WAIT_READY', self.now()
        self.fut = self.fut_t = None
        self.map = self.pose = self.scan = self.scan_t = self.batt = None
        self.home = None
        self.enter_start = None
        self.to_sent = False
        self.to_sent_t = 0.0
        self.last_log = 0.0
        self.ex_cmd = None
        self.ex_t = 0.0
        self.ex_done = self.ex_reached = False
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        ap = self.P('ap_prefix')
        self.mode_c = self.create_client(ModeSwitch, ap + '/mode_switch')
        self.arm_c = self.create_client(ArmMotor, ap + '/arm_motors')
        self.to_c = self.create_client(Takeoff, ap + '/experimental/takeoff')
        self.vel = self.create_publisher(TwistStamped, ap + '/cmd_vel', 10)
        self.en = self.create_publisher(Bool, '/explore/enable', 10)
        self.goal = self.create_publisher(PoseStamped, '/explore/goal', 10)
        qm = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), qm)
        self.create_subscription(PoseStamped, ap + '/pose/filtered', lambda m: setattr(self, 'pose', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_2d', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(BatteryState, ap + '/battery', lambda m: setattr(self, 'batt', m), qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/explore/cmd_vel', self.on_ex, 10)
        self.create_subscription(Bool, '/explore/done', lambda m: setattr(self, 'ex_done', m.data), 10)
        self.create_subscription(Bool, '/explore/reached', lambda m: setattr(self, 'ex_reached', m.data), 10)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, m):
        self.scan, self.scan_t = m, self.now()

    def on_ex(self, m):
        self.ex_cmd, self.ex_t = m, self.now()

    def go(self, s):
        self.get_logger().info(f'{self.state} -> {s}')
        self.state, self.t_state, self.fut = s, self.now(), None

    def call(self, client, req):
        """Single in-flight service call; returns result when done, else None."""
        if self.fut is None:
            self.fut, self.fut_t = client.call_async(req), self.now()
        elif self.fut.done():
            r, self.fut = self.fut.result(), None
            return r
        elif self.now() - self.fut_t > 5.0:
            self.fut = None
        return None

    def xy(self):
        try:
            T = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            return T.transform.translation.x, T.transform.translation.y
        except Exception:
            return None

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0, hold_alt=True):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = vx, -vy, wz  # FLU -> FRD
        if hold_alt and self.pose:
            m.twist.linear.z = max(-0.5, min(0.5, 1.0 * (self.P('alt') - self.pose.pose.position.z)))
        self.vel.publish(m)

    def fly_explorer(self):
        sensors_ok = self.scan_t and self.now() - self.scan_t < 1.0 and self.xy() is not None
        fresh = self.ex_cmd is not None and self.now() - self.ex_t < 0.5
        if sensors_ok and fresh:
            t = self.ex_cmd.twist
            self.send_vel(t.linear.x, t.linear.y, t.angular.z)
        else:
            self.send_vel()  # hold position, keep altitude

    def low_battery(self):
        if self.batt is None:
            return False
        p = self.batt.percentage
        return math.isfinite(p) and 0.0 < p < self.P('batt_return')

    # ---------- state machine ----------
    def tick(self):
        s, t = self.state, self.now() - self.t_state
        z = self.pose.pose.position.z if self.pose else 0.0
        self.en.publish(Bool(data=s in ('EXPLORE', 'RETURN')))
        if self.now() - self.last_log > 2.0:
            self.last_log = self.now()
            self.get_logger().info(f'state={s} z={z:.2f} scan_age={(self.now() - self.scan_t) if self.scan_t else -1:.1f}s map={self.map is not None}')

        if s == 'WAIT_READY':
            known = self.map is not None and np.any(np.array(self.map.data) != -1)
            if (known and self.pose and self.scan_t and self.xy() and self.mode_c.service_is_ready()
                    and self.arm_c.service_is_ready() and self.to_c.service_is_ready()):
                self.home = self.xy()
                self.get_logger().info(f'home (map frame) = {self.home}')
                self.go('GUIDED')
        elif s == 'GUIDED':
            r = self.call(self.mode_c, ModeSwitch.Request(mode=GUIDED))
            if r is not None and r.status:
                self.go('ARM')
        elif s == 'ARM':
            r = self.call(self.arm_c, ArmMotor.Request(arm=True))
            if r is not None and bool(getattr(r, 'result', getattr(r, 'status', False))):
                self.go('TAKEOFF')
        elif s == 'TAKEOFF':
            if not self.to_sent:
                r = self.call(self.to_c, Takeoff.Request(alt=float(self.P('alt'))))
                if r is not None:
                    self.to_sent = bool(r.status)
                    self.to_sent_t = self.now()
            else:
                since = self.now() - self.to_sent_t
                if z > self.P('alt') - 0.15 or (z > 0.4 and since > 20):
                    self.enter_start = self.xy()
                    self.go('ENTER_MAZE')
                elif since > 15 and z < 0.1:
                    self.get_logger().warn('takeoff accepted but drone is not climbing (disarmed/reset?): re-arming')
                    self.to_sent = False
                    self.go('GUIDED')
        elif s == 'ENTER_MAZE':
            pos = self.xy()
            moved = math.hypot(pos[0] - self.enter_start[0], pos[1] - self.enter_start[1]) if (pos and self.enter_start) else 0.0
            front_min, vy_corr = 99.0, 0.0
            if self.scan:
                sc = self.scan
                l_min = r_min = 99.0
                for k, rg in enumerate(sc.ranges):
                    if not math.isfinite(rg) or rg < sc.range_min:
                        continue
                    a = sc.angle_min + k * sc.angle_increment
                    if abs(a) < 0.35:
                        front_min = min(front_min, rg)
                    elif 0.5 < a < 2.0:
                        l_min = min(l_min, rg)
                    elif -2.0 < a < -0.5:
                        r_min = min(r_min, rg)
                if l_min < 1.5 and r_min < 1.5:
                    vy_corr = max(-0.2, min(0.2, 0.5 * (l_min - r_min)))
            if moved >= self.P('enter_dist') or front_min < 0.65 or t > 10.0:
                self.send_vel(0.0, 0.0, 0.0)
                self.go('EXPLORE')
            else:
                self.send_vel(vx=float(self.P('enter_speed')), vy=vy_corr, wz=0.0)
        elif s == 'EXPLORE':
            self.fly_explorer()
            if self.ex_done or t > self.P('explore_timeout') or self.low_battery():
                self.get_logger().warn('exploration ended (done/timeout/battery) -> RETURN')
                self.go('RETURN')
        elif s == 'RETURN':
            g = PoseStamped()
            g.header.frame_id = 'map'
            g.pose.position.x, g.pose.position.y = self.home
            self.goal.publish(g)
            self.fly_explorer()
            if self.ex_reached or t > self.P('return_timeout'):
                self.go('LAND')
        elif s == 'LAND':
            self.call(self.mode_c, ModeSwitch.Request(mode=LAND))
            if t > 3.0 and (z < 0.15 or t > 30):
                self.go('SAVE')
        elif s == 'SAVE':
            self.save()
            self.go('DONE')

    # ---------- outputs ----------
    def save(self):
        m = self.map
        if m is None:
            return
        h, w, res = m.info.height, m.info.width, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        a = np.array(m.data, dtype=np.int8).reshape(h, w)
        img = np.full((h, w), 205, np.uint8)
        img[a == 0], img[a >= 50] = 254, 0
        pgm = os.path.join(self.out, 'map.pgm')
        with open(pgm, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode() + np.flipud(img).tobytes())
        with open(os.path.join(self.out, 'map.yaml'), 'w') as f:
            f.write(f'image: map.pgm\nresolution: {res}\norigin: [{ox}, {oy}, 0.0]\nnegate: 0\n'
                    'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
        dets = []
        try:
            with open(os.path.join(self.out, 'detections.json')) as f:
                dets = json.load(f)
        except Exception:
            pass
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8))
        ax.imshow(img, cmap='gray', origin='lower', extent=[ox, ox + w * res, oy, oy + h * res])
        for d in dets:
            c, mk = ('red', 'o') if d['cls'] == 'human' else ('orange', 's')
            ax.scatter(d['x'], d['y'], c=c, marker=mk, s=120, edgecolors='k', zorder=3)
            ax.annotate(d['cls'], (d['x'], d['y']), xytext=(5, 5), textcoords='offset points', color=c)
        if self.home:
            ax.scatter(*self.home, c='blue', marker='^', s=100, label='start/exit')
        ax.set_title('Explored map: humans (red), objects (orange)')
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.legend(loc='upper right')
        fig.savefig(os.path.join(self.out, 'map.png'), dpi=150)
        self.get_logger().info(f'saved map.pgm/map.yaml/map.png/detections.json in {self.out}')


def main():
    rclpy.init()
    rclpy.spin(Mission())
