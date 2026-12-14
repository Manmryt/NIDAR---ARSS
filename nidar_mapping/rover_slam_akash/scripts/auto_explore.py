#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        self.declare_parameter('max_time', 900.0)
        self.declare_parameter('speed', 0.25)
        self.declare_parameter('wall_dist', 0.55)
        self.max_time = self.get_parameter('max_time').value
        self.speed = self.get_parameter('speed').value
        self.d = self.get_parameter('wall_dist').value
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.t0 = None
        self.last_log = 0.0
        self.done = False

    def sector(self, msg, lo, hi):
        best = 12.0
        for i, r in enumerate(msg.ranges):
            a = math.degrees(msg.angle_min + i * msg.angle_increment)
            if lo <= a <= hi and math.isfinite(r) and r > msg.range_min:
                best = min(best, r)
        return best

    def ray(self, msg, deg):
        return self.sector(msg, deg - 5, deg + 5)

    def on_scan(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        cmd = Twist()
        if t > self.max_time:
            self.pub.publish(cmd)
            if not self.done:
                self.done = True
                self.get_logger().info('DONE. Save the map now with 5_save_map.sh')
            return
        front = self.sector(msg, -25, 25)
        fr = self.ray(msg, -45)
        right = self.ray(msg, -90)
        br = self.ray(msg, -135)
        closest = self.sector(msg, -180, 180)
        if closest < 0.2:
            cmd.linear.x = -0.1
            cmd.angular.z = 0.5
        elif front < 0.6:
            cmd.angular.z = 0.7
        elif right > 1.6 and fr > 1.6:
            cmd.linear.x = 0.12
            cmd.angular.z = -0.5
        else:
            w = -(1.5 * (right - self.d) + 0.8 * (fr - br))
            w = max(-0.8, min(0.8, w))
            cmd.angular.z = w
            cmd.linear.x = self.speed if abs(w) < 0.4 else 0.12
        self.pub.publish(cmd)
        if t - self.last_log > 30.0:
            self.last_log = t
            self.get_logger().info('exploring: %d s of %d s' % (t, self.max_time))


def main():
    rclpy.init()
    node = WallFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
