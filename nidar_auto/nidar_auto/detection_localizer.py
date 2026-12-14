"""Pixel column -> bearing, lidar range at that bearing -> map-frame point. Dedup, confirm, markers, JSON."""
import json
import math
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

COL = {'human': (1.0, 0.0, 0.0), 'object': (1.0, 0.55, 0.0)}


class Localizer(Node):
    def __init__(self):
        super().__init__('detection_localizer')
        for k, v in dict(hfov=1.047, merge_dist=0.5, confirm_hits=3, window=2,
                         output_dir='~/nidar_out').items():
            self.declare_parameter(k, v)
        self.out = os.path.expanduser(self.get_parameter('output_dir').value)
        os.makedirs(self.out, exist_ok=True)
        self.tracks = []
        self.scan = None
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(String, '/thermal/detections', self.cb, 10)
        self.mp = self.create_publisher(MarkerArray, '/detections_markers', 1)
        self.create_timer(1.0, self.publish_markers)

    def range_at(self, a):
        s = self.scan
        i = int(round((a - s.angle_min) / s.angle_increment))
        w = self.get_parameter('window').value
        vals = [s.ranges[j] for j in range(max(0, i - w), min(len(s.ranges), i + w + 1))
                if math.isfinite(s.ranges[j]) and s.range_min < s.ranges[j] < s.range_max]
        return min(vals) if vals else None

    def cb(self, msg):
        if self.scan is None:
            return
        d = json.loads(msg.data)
        w = d['w']
        f = (w / 2) / math.tan(self.get_parameter('hfov').value / 2)
        try:
            T = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return
        q = T.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        for det in d['dets']:
            a = math.atan2(w / 2 - det['u'], f)  # image right = negative angle (left positive)
            r = self.range_at(a)
            if r is None:
                continue
            bx, by = r * math.cos(a), r * math.sin(a)
            x = T.transform.translation.x + bx * math.cos(yaw) - by * math.sin(yaw)
            y = T.transform.translation.y + bx * math.sin(yaw) + by * math.cos(yaw)
            self.add(det['cls'], x, y)

    def add(self, cls, x, y):
        md = self.get_parameter('merge_dist').value
        best = None
        for t in self.tracks:
            dd = math.hypot(t['x'] - x, t['y'] - y)
            if t['cls'] == cls and dd < md and (best is None or dd < best[0]):
                best = (dd, t)
        if best:
            t = best[1]
            t['x'] = (t['x'] * t['n'] + x) / (t['n'] + 1)
            t['y'] = (t['y'] * t['n'] + y) / (t['n'] + 1)
            t['n'] += 1
            if t['n'] == self.get_parameter('confirm_hits').value:
                self.get_logger().info(f"CONFIRMED {cls} at ({t['x']:.2f}, {t['y']:.2f})")
                self.dump()
        else:
            self.tracks.append(dict(cls=cls, x=x, y=y, n=1))

    def confirmed(self):
        return [t for t in self.tracks if t['n'] >= self.get_parameter('confirm_hits').value]

    def dump(self):
        data = [dict(cls=t['cls'], x=round(t['x'], 3), y=round(t['y'], 3), hits=t['n']) for t in self.confirmed()]
        with open(os.path.join(self.out, 'detections.json'), 'w') as fh:
            json.dump(data, fh, indent=2)

    def publish_markers(self):
        ma = MarkerArray()
        for i, t in enumerate(self.confirmed()):
            c = COL[t['cls']]
            for k, (typ, z, sc) in enumerate(((Marker.CYLINDER, 0.5, 0.4), (Marker.TEXT_VIEW_FACING, 1.0, 0.3))):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns, m.id, m.type, m.action = 'det', i * 2 + k, typ, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = t['x'], t['y'], z
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = sc
                m.scale.z = 1.0 if typ == Marker.CYLINDER else sc
                m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], 0.9 if k == 0 else 1.0
                m.text = t['cls']
                ma.markers.append(m)
        self.mp.publish(ma)
        self.dump()


def main():
    rclpy.init()
    rclpy.spin(Localizer())
