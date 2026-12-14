import math
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64, Header
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan, JointState, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from laser_geometry import LaserProjection
import tf2_ros
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud


def quat_to_roll_pitch(q):
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    pitch = math.asin(sinp)
    return roll, pitch


class DualModeLidarController(Node):
    def __init__(self):
        super().__init__('dual_mode_lidar_controller')
        self.speed = 0.6
        self.base_frame = 'base_link'
        self.target_frame = 'odom'
        self.z_cutoff = -0.06
        self.max_tilt_rad = math.radians(5.0)

        self.lp = LaserProjection()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.mode = 'NAV_2D'
        self.cmd_angle = 0.0
        self.actual_angle = 0.0
        self.scan_chunks = []
        self.last_sweep_stamp = None

        self.servo_pub = self.create_publisher(Float64, '/lidar_servo/cmd_pos', 10)
        self.scan_2d_pub = self.create_publisher(LaserScan, '/scan_2d', 10)
        self.cloud_3d_pub = self.create_publisher(PointCloud2, '/lidar_3d/points', 10)
        self.cloud_complete_pub = self.create_publisher(PointCloud2, '/lidar_3d/cloud_complete', 10)

        self.create_subscription(LaserScan, '/rplidar/scan', self.scan_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_service(Trigger, '/trigger_3d_scan', self.trigger_cb)
        self.create_timer(0.02, self.control_loop)
        self.get_logger().info('DualModeLidarController ready (2D SLAM + 3D servo scan).')

    def joint_cb(self, msg):
        if 'lidar_pitch_servo_joint' in msg.name:
            self.actual_angle = msg.position[msg.name.index('lidar_pitch_servo_joint')]

    def trigger_cb(self, req, res):
        if self.mode != 'NAV_2D':
            res.success, res.message = False, f'Busy in mode {self.mode}'
            return res
        self.scan_chunks.clear()
        self.mode = 'TO_POS90'
        self.get_logger().info('Mode -> TO_POS90')
        res.success, res.message = True, 'Started bottom-hemisphere 3D scan.'
        return res

    def control_loop(self):
        dt = 0.02
        if self.mode == 'NAV_2D':
            self.cmd_angle = 0.0
        elif self.mode == 'TO_POS90':
            self.cmd_angle = min(math.pi / 2.0, self.cmd_angle + 2.0 * self.speed * dt)
            if self.cmd_angle >= math.pi / 2.0 - 0.01 and abs(self.actual_angle - math.pi / 2.0) < 0.12:
                self.mode = 'SWEEP_TO_NEG90'
                self.get_logger().info('Mode -> SWEEP_TO_NEG90 (recording 3D)')
        elif self.mode == 'SWEEP_TO_NEG90':
            self.cmd_angle = max(-math.pi / 2.0, self.cmd_angle - self.speed * dt)
            if self.cmd_angle <= -math.pi / 2.0 + 0.01 and abs(self.actual_angle + math.pi / 2.0) < 0.12:
                self.mode = 'RETURN_ZERO'
                total_pts = sum(c.shape[0] for c in self.scan_chunks)
                self.get_logger().info(f'Mode -> RETURN_ZERO (collected {total_pts} pts)')
        elif self.mode == 'RETURN_ZERO':
            self.cmd_angle = min(0.0, self.cmd_angle + 2.0 * self.speed * dt)
            if self.cmd_angle >= -0.01 and abs(self.actual_angle) < 0.08:
                self.cmd_angle = 0.0
                self.publish_final_cloud()
                self.mode = 'NAV_2D'
        self.servo_pub.publish(Float64(data=self.cmd_angle))

    def _lookup_tf(self, target, source, stamp):
        try:
            return self.tf_buffer.lookup_transform(target, source, stamp, Duration(seconds=0.05))
        except Exception:
            return self.tf_buffer.lookup_transform(target, source, Time())

    def scan_cb(self, scan_msg):
        stamp = Time.from_msg(scan_msg.header.stamp)

        if self.mode == 'NAV_2D' and abs(self.actual_angle) < 0.05:
            try:
                tf_odom = self._lookup_tf(self.target_frame, self.base_frame, stamp)
                roll, pitch = quat_to_roll_pitch(tf_odom.transform.rotation)
                if abs(roll) <= self.max_tilt_rad and abs(pitch) <= self.max_tilt_rad:
                    self.scan_2d_pub.publish(scan_msg)
            except Exception:
                self.scan_2d_pub.publish(scan_msg)
            return

        if self.mode != 'SWEEP_TO_NEG90':
            return

        try:
            tf_base = self._lookup_tf(self.base_frame, scan_msg.header.frame_id, stamp)
            tf_odom = self._lookup_tf(self.target_frame, self.base_frame, stamp)

            cloud_base = do_transform_cloud(self.lp.projectLaser(scan_msg), tf_base)
            pts_base = np.asarray(
                pc2.read_points_list(cloud_base, field_names=('x', 'y', 'z'), skip_nans=True),
                dtype=np.float32,
            )
            if pts_base.size == 0:
                return

            lower_pts = pts_base[pts_base[:, 2] < self.z_cutoff]
            if lower_pts.shape[0] == 0:
                return

            cloud_odom = do_transform_cloud(
                pc2.create_cloud_xyz32(cloud_base.header, lower_pts.tolist()), tf_odom
            )
            pts_odom = np.asarray(
                pc2.read_points_list(cloud_odom, field_names=('x', 'y', 'z'), skip_nans=True),
                dtype=np.float32,
            )
            if pts_odom.shape[0] == 0:
                return

            self.scan_chunks.append(pts_odom)
            self.last_sweep_stamp = scan_msg.header.stamp
            self.cloud_3d_pub.publish(cloud_odom)
        except Exception as e:
            self.get_logger().warn(f'scan_cb TF skip: {e}')

    def publish_final_cloud(self):
        if not self.scan_chunks:
            self.get_logger().warn('0 points collected!')
            return
        all_pts = np.vstack(self.scan_chunks)
        stamp = self.last_sweep_stamp or self.get_clock().now().to_msg()
        msg = pc2.create_cloud_xyz32(Header(stamp=stamp, frame_id=self.target_frame), all_pts.tolist())
        self.cloud_complete_pub.publish(msg)
        self.get_logger().info(f'Published /lidar_3d/cloud_complete: {all_pts.shape[0]} points.')
        self.scan_chunks.clear()


def main(args=None):
    rclpy.init(args=args)
    node = DualModeLidarController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
