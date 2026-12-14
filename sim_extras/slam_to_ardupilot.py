import math, os, time
os.environ['MAVLINK20'] = '1'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
import tf2_ros
from pymavlink import mavutil

class SlamToArduPilot(Node):
    def __init__(self):
        super().__init__('slam_to_ardupilot')
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.has_pose = False
        self.create_subscription(
            PoseStamped, '/ap/pose/filtered',
            lambda m: setattr(self, 'has_pose', True), qos_profile_sensor_data)
        self.mav = mavutil.mavlink_connection('tcp:127.0.0.1:5762', source_system=255)
        self.get_logger().info('Waiting for ArduPilot heartbeat...')
        self.mav.wait_heartbeat()
        self.get_logger().info('Heartbeat received! Streaming ExternalNav (no GPS)...')
        self.last_origin = self.last_log = 0.0
        self.create_timer(0.05, self.tick)

    def tick(self):
        while self.mav.recv_match(blocking=False):
            pass
        now = time.time()
        if not self.has_pose and now - self.last_origin > 2.0:
            self.last_origin = now
            self.mav.mav.set_gps_global_origin_send(self.mav.target_system, 238315000, 912868000, 0)
        if now - self.last_log > 5.0:
            self.last_log = now
            self.get_logger().info(f'ExternalNav active | /ap/pose/filtered={self.has_pose}')
        try:
            T = self.tf.lookup_transform('odom', 'base_link', rclpy.time.Time())
            x, y, z = T.transform.translation.x, T.transform.translation.y, T.transform.translation.z
            q = T.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return
        ned_x, ned_y, ned_z = y, x, -z
        ned_yaw = math.atan2(math.sin(math.pi / 2 - yaw), math.cos(math.pi / 2 - yaw))
        self.mav.mav.vision_position_estimate_send(int(now * 1e6), ned_x, ned_y, ned_z, 0.0, 0.0, ned_yaw)

rclpy.init()
rclpy.spin(SlamToArduPilot())
