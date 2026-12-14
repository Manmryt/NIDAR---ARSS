"""Publish odom->base_link from ArduPilot EKF pose (/ap/pose/filtered). slam_toolbox adds map->odom."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster


class PoseTF(Node):
    def __init__(self):
        super().__init__('pose_tf')
        self.br = TransformBroadcaster(self)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = m.pose.position.x
        t.transform.translation.y = m.pose.position.y
        t.transform.translation.z = m.pose.position.z
        t.transform.rotation = m.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(PoseTF())
