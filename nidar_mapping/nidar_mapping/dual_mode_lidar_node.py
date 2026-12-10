import math, rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64, Header
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan, JointState, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from laser_geometry import LaserProjection
import tf2_ros
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

class DualModeLidarController(Node):
    def __init__(self):
        super().__init__('dual_mode_lidar_controller')
        self.speed, self.base_frame, self.target_frame, self.z_cutoff = 0.6, 'base_link', 'odom', -0.06
        self.lp, self.tf_buffer = LaserProjection(), tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.mode, self.cmd_angle, self.actual_angle, self.points_3d = 'NAV_2D', 0.0, 0.0, []
        self.servo_pub = self.create_publisher(Float64, '/lidar_servo/cmd_pos', 10)
        self.scan_2d_pub = self.create_publisher(LaserScan, '/scan_2d', 10)
        self.cloud_3d_pub = self.create_publisher(PointCloud2, '/lidar_3d/points', 10)
        self.create_subscription(LaserScan, '/rplidar/scan', self.scan_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_service(Trigger, '/trigger_3d_scan', self.trigger_cb)
        self.create_timer(0.02, self.control_loop)
    def joint_cb(self, msg):
        if 'lidar_pitch_servo_joint' in msg.name:
            self.actual_angle = msg.position[msg.name.index('lidar_pitch_servo_joint')]

    def trigger_cb(self, req, res):
        if self.mode != 'NAV_2D':
            res.success, res.message = False, f'Busy in mode {self.mode}'
            return res
        self.points_3d.clear()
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
                self.get_logger().info(f'Mode -> RETURN_ZERO (collected {len(self.points_3d)} pts)')
        elif self.mode == 'RETURN_ZERO':
            self.cmd_angle = min(0.0, self.cmd_angle + 2.0 * self.speed * dt)
            if self.cmd_angle >= -0.01 and abs(self.actual_angle) < 0.08:
                self.cmd_angle = 0.0
                self.publish_final_cloud()
                self.mode = 'NAV_2D'
        self.servo_pub.publish(Float64(data=self.cmd_angle))
    def scan_cb(self, scan_msg):
        if self.mode == 'NAV_2D' and abs(self.actual_angle) < 0.05:
            self.scan_2d_pub.publish(scan_msg)
            return
        if self.mode != 'SWEEP_TO_NEG90':
            return
        try:
            tf_base = self.tf_buffer.lookup_transform(self.base_frame, scan_msg.header.frame_id, Time())
            tf_odom = self.tf_buffer.lookup_transform(self.target_frame, self.base_frame, Time())
            cloud_base = do_transform_cloud(self.lp.projectLaser(scan_msg), tf_base)
            lower_pts = [(float(p[0]), float(p[1]), float(p[2])) for p in pc2.read_points_list(cloud_base, field_names=('x', 'y', 'z'), skip_nans=True) if p[2] < self.z_cutoff]
            if not lower_pts:
                return
            cloud_odom = do_transform_cloud(pc2.create_cloud_xyz32(cloud_base.header, lower_pts), tf_odom)
            self.points_3d.extend((float(p[0]), float(p[1]), float(p[2])) for p in pc2.read_points_list(cloud_odom, field_names=('x', 'y', 'z'), skip_nans=True))
            self.cloud_3d_pub.publish(pc2.create_cloud_xyz32(Header(stamp=scan_msg.header.stamp, frame_id=self.target_frame), self.points_3d))
        except Exception as e:
            self.get_logger().error(f'scan_cb error: {e}')

    def publish_final_cloud(self):
        if not self.points_3d:
            self.get_logger().warn('0 points collected!')
            return
        self.cloud_3d_pub.publish(pc2.create_cloud_xyz32(Header(stamp=self.get_clock().now().to_msg(), frame_id=self.target_frame), self.points_3d))
        self.get_logger().info(f'Published final 3D cloud: {len(self.points_3d)} points.')
        self.points_3d.clear()

def main(args=None):
    rclpy.init(args=args)
    node = DualModeLidarController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
