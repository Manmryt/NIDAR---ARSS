#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
import tf2_ros


class AutoScanTrigger(Node):
    def __init__(self):
        super().__init__('auto_scan_trigger')
        self.declare_parameter('trigger_mode', 'junction')   # 'junction' or 'timer'
        self.declare_parameter('interval_sec', 12.0)
        self.declare_parameter('open_dist_m', 1.15)
        self.declare_parameter('min_scan_spacing_m', 1.3)
        self.declare_parameter('cooldown_sec', 10.0)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cli = self.create_client(Trigger, '/trigger_3d_scan')
        self.hold_pub = self.create_publisher(Bool, '/hold_for_scan', 10)
        self.create_subscription(LaserScan, '/scan_2d', self.scan_cb, 10)

        self.scanned_spots = []
        self.last_trigger_ns = 0
        self.hold_until_ns = 0
        self.create_timer(0.5, self.timer_cb)
        self.get_logger().info(
            f"AutoScanTrigger active in '{self.get_parameter('trigger_mode').value}' mode"
        )

    def _get_drone_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
            return tf.transform.translation.x, tf.transform.translation.y
        except Exception:
            return None

    def _try_trigger(self, reason, x, y):
        now_ns = self.get_clock().now().nanoseconds
        cooldown = self.get_parameter('cooldown_sec').value * 1e9
        if now_ns - self.last_trigger_ns < cooldown or not self.cli.service_is_ready():
            return
        self.last_trigger_ns = now_ns
        self.hold_until_ns = now_ns + int(8.5 * 1e9)
        self.scanned_spots.append((x, y))
        self.hold_pub.publish(Bool(data=True))
        self.get_logger().info(f'Triggering 3D servo scan ({reason}) at ({x:.2f}, {y:.2f})')
        self.cli.call_async(Trigger.Request())

    def timer_cb(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > self.hold_until_ns:
            self.hold_pub.publish(Bool(data=False))
        if self.get_parameter('trigger_mode').value != 'timer':
            return
        xy = self._get_drone_xy()
        if xy is None:
            return
        if now_ns - self.last_trigger_ns >= self.get_parameter('interval_sec').value * 1e9:
            self._try_trigger('fixed timer', xy[0], xy[1])

    def scan_cb(self, msg):
        if self.get_parameter('trigger_mode').value != 'junction':
            return
        xy = self._get_drone_xy()
        if xy is None:
            return
        x, y = xy
        if y < -7.1:
            return
        if any(math.hypot(x - sx, y - sy) < self.get_parameter('min_scan_spacing_m').value
               for sx, sy in self.scanned_spots):
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        if not np.any(valid):
            return

        open_dirs = 0
        open_thresh = self.get_parameter('open_dist_m').value
        for target_ang in (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0):
            diff = np.abs(np.arctan2(np.sin(angles - target_ang), np.cos(angles - target_ang)))
            sector = valid & (diff < math.radians(20.0))
            if np.any(sector) and float(np.median(ranges[sector])) >= open_thresh:
                open_dirs += 1

        if open_dirs >= 3:
            self._try_trigger(f'junction/room ({open_dirs} open sides)', x, y)


def main(args=None):
    rclpy.init(args=args)
    node = AutoScanTrigger()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
