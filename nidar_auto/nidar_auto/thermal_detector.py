"""Threshold thermal image into HUMAN (hot) and OBJECT (cold) blobs. Publishes JSON on /thermal/detections."""
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import Image
from std_msgs.msg import String


class ThermalDetector(Node):
    def __init__(self):
        super().__init__('thermal_detector')
        for k, v in dict(kelvin_per_count=0.01, human_lo=330.0, human_hi=350.0,
                         object_lo=260.0, object_hi=280.0, min_area=6).items():
            self.declare_parameter(k, v)
        self.pub = self.create_publisher(String, '/thermal/detections', 10)
        self.create_subscription(Image, '/thermal/image', self.cb, qos_profile_sensor_data)
        self.last_log = 0.0

    def cb(self, m):
        p = self.get_parameter
        dt = np.uint16 if m.encoding in ('mono16', '16UC1') else np.uint8
        img = np.frombuffer(m.data, dtype=dt).reshape(m.height, m.width).astype(np.float32)
        temp = img * p('kelvin_per_count').value
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_log > 5.0:  # use this to calibrate kelvin_per_count and the bands
            self.get_logger().info(f'thermal min={temp.min():.1f} max={temp.max():.1f} K')
            self.last_log = now
        dets = []
        for cls, lo, hi in (('human', p('human_lo').value, p('human_hi').value),
                            ('object', p('object_lo').value, p('object_hi').value)):
            lab, n = ndimage.label((temp >= lo) & (temp <= hi))
            for i in range(1, n + 1):
                ys, xs = np.nonzero(lab == i)
                if len(xs) >= p('min_area').value:
                    dets.append(dict(cls=cls, u=float(xs.mean()), v=float(ys.mean()), area=int(len(xs))))
        if dets:
            self.pub.publish(String(data=json.dumps(dict(w=m.width, h=m.height, dets=dets))))


def main():
    rclpy.init()
    rclpy.spin(ThermalDetector())
