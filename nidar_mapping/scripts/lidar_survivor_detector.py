#!/usr/bin/env python3
import json
import math
from collections import deque
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud


class LidarSurvivorDetector(Node):
    def __init__(self):
        super().__init__('lidar_survivor_detector')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('pitch_m', 1.05)
        self.declare_parameter('entry_x', 0.0)
        self.declare_parameter('entry_y', 1.425)
        self.declare_parameter('entry_col', 11)
        self.declare_parameter('entry_row', 0)

        self.declare_parameter('z_min_rel', 0.07)
        self.declare_parameter('z_max_rel', 0.45)
        self.declare_parameter('wall_z_thresh', 0.50)
        self.declare_parameter('wall_grid_res', 0.10)
        self.declare_parameter('cluster_grid_res', 0.12)
        self.declare_parameter('min_cluster_pts', 12)
        self.declare_parameter('merge_radius_m', 0.85)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.survivors = []

        self.create_subscription(PointCloud2, '/lidar_3d/cloud_complete', self.cloud_cb, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.survivor_pub = self.create_publisher(String, '/survivors', qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/survivor_markers', qos)
        self.create_timer(1.0, lambda: self._publish_outputs(self.get_parameter('map_frame').value))
        self.get_logger().info('LidarSurvivorDetector listening on /lidar_3d/cloud_complete')

    def cloud_cb(self, msg):
        map_frame = self.get_parameter('map_frame').value
        cloud_map = msg

        if msg.header.frame_id != map_frame:
            try:
                stamp = Time.from_msg(msg.header.stamp)
                tf_map = self.tf_buffer.lookup_transform(
                    map_frame, msg.header.frame_id, stamp, Duration(seconds=0.2)
                )
                cloud_map = do_transform_cloud(msg, tf_map)
            except Exception:
                try:
                    tf_map = self.tf_buffer.lookup_transform(map_frame, msg.header.frame_id, Time())
                    cloud_map = do_transform_cloud(msg, tf_map)
                except Exception as e2:
                    self.get_logger().error(f'Cannot transform to {map_frame}: {e2}')
                    return

        pts = np.asarray(
            pc2.read_points_list(cloud_map, field_names=('x', 'y', 'z'), skip_nans=True),
            dtype=np.float32,
        )
        if pts.shape[0] < 50:
            return

        floor_z = float(np.percentile(pts[:, 2], 5))
        z_rel = pts[:, 2] - floor_z

        wall_res = self.get_parameter('wall_grid_res').value
        wall_z = self.get_parameter('wall_z_thresh').value
        wall_pts = pts[z_rel >= wall_z]
        wall_cells = set()
        if wall_pts.shape[0] > 0:
            w_gx = np.floor(wall_pts[:, 0] / wall_res).astype(np.int32)
            w_gy = np.floor(wall_pts[:, 1] / wall_res).astype(np.int32)
            for gx, gy in zip(w_gx, w_gy):
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        wall_cells.add((int(gx + dx), int(gy + dy)))

        z_min = self.get_parameter('z_min_rel').value
        z_max = self.get_parameter('z_max_rel').value
        band_mask = (z_rel >= z_min) & (z_rel <= z_max)
        cand_pts = pts[band_mask]
        cand_z_rel = z_rel[band_mask]
        if cand_pts.shape[0] == 0:
            self.get_logger().info('3D scan clear: no floor objects found.')
            return

        keep_idx = [
            i for i in range(cand_pts.shape[0])
            if (int(math.floor(cand_pts[i, 0] / wall_res)),
                int(math.floor(cand_pts[i, 1] / wall_res))) not in wall_cells
        ]
        if not keep_idx:
            self.get_logger().info('3D scan clear after removing walls.')
            return

        obj_pts = cand_pts[keep_idx]
        obj_z = cand_z_rel[keep_idx]

        c_res = self.get_parameter('cluster_grid_res').value
        cell_to_indices = {}
        for i in range(obj_pts.shape[0]):
            key = (int(math.floor(obj_pts[i, 0] / c_res)), int(math.floor(obj_pts[i, 1] / c_res)))
            cell_to_indices.setdefault(key, []).append(i)

        visited = set()
        min_pts = self.get_parameter('min_cluster_pts').value
        found = 0

        for start_cell in cell_to_indices:
            if start_cell in visited:
                continue
            q = deque([start_cell])
            visited.add(start_cell)
            cluster_idx = []
            while q:
                cx_i, cy_i = q.popleft()
                cluster_idx.extend(cell_to_indices[(cx_i, cy_i)])
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cx_i + dx, cy_i + dy)
                        if nb in cell_to_indices and nb not in visited:
                            visited.add(nb)
                            q.append(nb)

            if len(cluster_idx) < min_pts:
                continue

            cpts = obj_pts[cluster_idx]
            cz = obj_z[cluster_idx]
            span = math.hypot(
                float(cpts[:, 0].max() - cpts[:, 0].min()),
                float(cpts[:, 1].max() - cpts[:, 1].min()),
            )
            peak_z = float(cz.max())
            if not (0.25 <= span <= 2.10 and 0.12 <= peak_z <= z_max):
                continue

            self._register_survivor(float(cpts[:, 0].mean()), float(cpts[:, 1].mean()))
            found += 1

        self.get_logger().info(
            f'Scan complete (floor_z={floor_z:.2f} m): {found} survivor(s) in sweep, {len(self.survivors)} total.'
        )
        self._publish_outputs(map_frame)

    def _to_grid_cell(self, x, y):
        pitch = self.get_parameter('pitch_m').value
        ex = self.get_parameter('entry_x').value
        ey = self.get_parameter('entry_y').value
        ec = self.get_parameter('entry_col').value
        er = self.get_parameter('entry_row').value
        return [int(ec + round((x - ex) / pitch)), int(er + round((y - ey) / pitch))]

    def _register_survivor(self, x, y):
        merge_r = self.get_parameter('merge_radius_m').value
        for s in self.survivors:
            if math.hypot(x - s['x'], y - s['y']) <= merge_r:
                n = s['count']
                s['x'] = (s['x'] * n + x) / (n + 1)
                s['y'] = (s['y'] * n + y) / (n + 1)
                s['count'] = n + 1
                s['cell'] = self._to_grid_cell(s['x'], s['y'])
                return
        if len(self.survivors) >= 6:
            return
        self.survivors.append({
            'id': len(self.survivors) + 1,
            'x': round(x, 3),
            'y': round(y, 3),
            'count': 1,
            'cell': self._to_grid_cell(x, y),
        })

    def _publish_outputs(self, frame_id):
        payload = [
            {'id': s['id'], 'x': round(s['x'], 3), 'y': round(s['y'], 3), 'cell': s['cell']}
            for s in self.survivors
        ]
        self.survivor_pub.publish(String(data=json.dumps(payload)))

        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        for s in self.survivors:
            sphere = Marker()
            sphere.header.frame_id = frame_id
            sphere.header.stamp = now
            sphere.ns = 'survivors'
            sphere.id = s['id'] * 2
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = s['x']
            sphere.pose.position.y = s['y']
            sphere.pose.position.z = 0.25
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.40
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 0.15, 0.1, 0.95
            ma.markers.append(sphere)

            label = Marker()
            label.header.frame_id = frame_id
            label.header.stamp = now
            label.ns = 'survivor_labels'
            label.id = s['id'] * 2 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = s['x']
            label.pose.position.y = s['y']
            label.pose.position.z = 0.85
            label.scale.z = 0.35
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f"S{s['id']} {s['cell']}"
            ma.markers.append(label)

        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = LidarSurvivorDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
