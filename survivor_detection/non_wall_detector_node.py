#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from scipy.ndimage import distance_transform_edt
from sklearn.cluster import DBSCAN
import tf2_ros


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    offsets = {f.name: f.offset for f in msg.fields}
    if not all(k in offsets for k in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float32)
    n_pts = msg.width * msg.height
    if n_pts == 0 or msg.point_step == 0:
        return np.empty((0, 3), dtype=np.float32)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    n_pts = min(n_pts, raw.size // msg.point_step)
    raw = raw[:n_pts * msg.point_step].reshape(n_pts, msg.point_step)
    endian = '>' if msg.is_bigendian else '<'
    f32 = np.dtype(endian + 'f4')
    x = raw[:, offsets['x']:offsets['x'] + 4].copy().view(f32).ravel()
    y = raw[:, offsets['y']:offsets['y'] + 4].copy().view(f32).ravel()
    z = raw[:, offsets['z']:offsets['z'] + 4].copy().view(f32).ravel()
    pts = np.column_stack((x, y, z))
    return pts[np.isfinite(pts).all(axis=1)]


def xyz_to_cloud(pts: np.ndarray, stamp, frame_id: str = 'map') -> PointCloud2:
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(len(pts))
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = np.ascontiguousarray(pts, dtype='<f4').tobytes()
    return msg


def quat_to_rot(qx, qy, qz, qw) -> np.ndarray:
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz),       2.0 * (qx * qz + qw * qy)],
        [2.0 * (qx * qy + qw * qz),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
        [2.0 * (qx * qz - qw * qy),       2.0 * (qy * qz + qw * qx),       1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


class NonWallDetector(Node):
    def __init__(self):
        super().__init__('non_wall_detector')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('cloud_topic', '/lidar_3d/cloud_complete')
        self.declare_parameter('marker_topic', '/non_wall_markers')
        self.declare_parameter('wall_margin', 0.16)
        self.declare_parameter('wall_3d_margin', 0.14)
        self.declare_parameter('floor_cut', 0.07)
        self.declare_parameter('ceiling_cut', 0.98)
        self.declare_parameter('upper_wall_min_z', 1.05)
        self.declare_parameter('upper_wall_max_z', 1.65)
        self.declare_parameter('drone_radius', 0.30)
        self.declare_parameter('voxel_size', 0.04)
        self.declare_parameter('map3d_voxel', 0.05)
        self.declare_parameter('dbscan_eps', 0.16)
        self.declare_parameter('dbscan_min_samples', 10)
        self.declare_parameter('max_flatness', 0.45)
        self.declare_parameter('merge_dist', 0.85)

        map_topic = self.get_parameter('map_topic').value
        cloud_topic = self.get_parameter('cloud_topic').value
        marker_topic = self.get_parameter('marker_topic').value

        self.wall_margin = float(self.get_parameter('wall_margin').value)
        self.wall_3d_margin = float(self.get_parameter('wall_3d_margin').value)
        self.floor_cut = float(self.get_parameter('floor_cut').value)
        self.ceiling_cut = float(self.get_parameter('ceiling_cut').value)
        self.upper_wall_min_z = float(self.get_parameter('upper_wall_min_z').value)
        self.upper_wall_max_z = float(self.get_parameter('upper_wall_max_z').value)
        self.drone_radius = float(self.get_parameter('drone_radius').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.map3d_voxel = float(self.get_parameter('map3d_voxel').value)
        self.dbscan_eps = float(self.get_parameter('dbscan_eps').value)
        self.dbscan_min_samples = int(self.get_parameter('dbscan_min_samples').value)
        self.max_flatness = float(self.get_parameter('max_flatness').value)
        self.merge_dist = float(self.get_parameter('merge_dist').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.grid = None
        self.wall_dist = None
        self.map_info = None
        self.last_map_shape = None
        self.scan_count = 0
        self.candidates = []
        self.junctions = []
        self.global_voxels = {}

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cloud_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(OccupancyGrid, map_topic, self.map_cb, map_qos)
        self.create_subscription(PointCloud2, cloud_topic, self.cloud_cb, cloud_qos)
        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.junction_pub = self.create_publisher(MarkerArray, '/junction_markers', 10)
        self.map3d_pub = self.create_publisher(PointCloud2, '/map_3d', map_qos)
        self.create_timer(1.0, self.publish_all_markers)

        self.get_logger().info(
            f'NonWallDetector ready -> /map_3d, /junction_markers, {marker_topic}'
        )

    def map_cb(self, msg: OccupancyGrid):
        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        wall_mask = grid >= 50
        if np.any(wall_mask):
            self.wall_dist = distance_transform_edt(~wall_mask) * msg.info.resolution
        else:
            self.wall_dist = np.full((h, w), 99.0, dtype=np.float32)
        self.grid = grid
        self.map_info = msg.info

        if self.last_map_shape != (w, h):
            self.last_map_shape = (w, h)
            self.get_logger().info(f'Map ready/resized: {w}x{h} (res={msg.info.resolution:.3f}m)')

    def _transform_to_map(self, pts: np.ndarray, src_frame: str):
        if not src_frame or src_frame == 'map':
            return pts
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', src_frame, rclpy.time.Time())
        except Exception as exc:
            self.get_logger().warn(f'TF lookup map <- {src_frame} failed: {exc}')
            return None
        tr = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        R = quat_to_rot(rot.x, rot.y, rot.z, rot.w)
        t = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
        return (pts.astype(np.float64) @ R.T + t).astype(np.float32)

    def _get_drone_xy(self):
        try:
            tf_msg = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return float(tf_msg.transform.translation.x), float(tf_msg.transform.translation.y)
        except Exception:
            return None

    def _record_junction(self, x: float, y: float):
        for j in self.junctions:
            if math.hypot(x - j['x'], y - j['y']) < 1.10:
                return
        self.junctions.append({'x': x, 'y': y})

    def _merge_candidate(self, center, size, flatness, n_pts):
        cx, cy, cz = center
        for cand in self.candidates:
            if math.hypot(cx - cand['cx'], cy - cand['cy']) < self.merge_dist:
                n = cand['hits'] + 1
                cand['cx'] = (cand['cx'] * cand['hits'] + cx) / n
                cand['cy'] = (cand['cy'] * cand['hits'] + cy) / n
                cand['cz'] = (cand['cz'] * cand['hits'] + cz) / n
                cand['dx'] = max(cand['dx'], size[0])
                cand['dy'] = max(cand['dy'], size[1])
                cand['dz'] = max(cand['dz'], size[2])
                cand['hits'] = n
                return False
        self.candidates.append({
            'cx': cx, 'cy': cy, 'cz': cz,
            'dx': size[0], 'dy': size[1], 'dz': size[2],
            'flat': flatness, 'pts': n_pts, 'hits': 1,
        })
        return True

    def _update_map3d(self, pts_map: np.ndarray, z_rel: np.ndarray):
        clean = pts_map[(z_rel >= 0.04) & (z_rel <= 1.70)]
        if len(clean) == 0:
            return
        keys = np.floor(clean / self.map3d_voxel).astype(np.int32)
        _, uidx = np.unique(keys, axis=0, return_index=True)
        for k, p in zip(keys[uidx], clean[uidx]):
            self.global_voxels[(int(k[0]), int(k[1]), int(k[2]))] = (float(p[0]), float(p[1]), float(p[2]))
        fused = np.array(list(self.global_voxels.values()), dtype=np.float32)
        self.map3d_pub.publish(xyz_to_cloud(fused, self.get_clock().now().to_msg(), 'map'))

    def cloud_cb(self, msg: PointCloud2):
        self.scan_count += 1
        if self.wall_dist is None or self.grid is None or self.map_info is None:
            self.get_logger().warn(f'[Scan #{self.scan_count}] Skipping: waiting for /map')
            return

        pts = cloud_to_xyz(msg)
        n_raw = len(pts)
        if n_raw == 0:
            return

        src_frame = msg.header.frame_id.lstrip('/')
        pts_map = self._transform_to_map(pts, src_frame)
        if pts_map is None:
            return

        floor_z = float(np.percentile(pts_map[:, 2], 2))
        z_rel = pts_map[:, 2] - floor_z

        # 1) Fuse clean open-top /map_3d and record scan junction
        self._update_map3d(pts_map, z_rel)
        drone_xy = self._get_drone_xy()
        if drone_xy is not None:
            self._record_junction(drone_xy[0], drone_xy[1])

        ox = self.map_info.origin.position.x
        oy = self.map_info.origin.position.y
        res = self.map_info.resolution
        w, h = self.map_info.width, self.map_info.height

        # 2) Roof-safe 3D upper-wall veto (1.05-1.65 m catches vertical walls, ignores ceiling & sitting humans)
        upper_pts = pts_map[(z_rel >= self.upper_wall_min_z) & (z_rel <= self.upper_wall_max_z)]
        wall_3d_dist = None
        if len(upper_pts) > 0:
            u_cols = np.floor((upper_pts[:, 0] - ox) / res).astype(np.int32)
            u_rows = np.floor((upper_pts[:, 1] - oy) / res).astype(np.int32)
            u_ok = (u_cols >= 0) & (u_cols < w) & (u_rows >= 0) & (u_rows < h)
            if np.any(u_ok):
                wall_3d_mask = np.zeros((h, w), dtype=bool)
                wall_3d_mask[u_rows[u_ok], u_cols[u_ok]] = True
                wall_3d_dist = distance_transform_edt(~wall_3d_mask) * res

        # 3) Survivor height band + drone body removal
        pts_z = pts_map[(z_rel >= self.floor_cut) & (z_rel <= self.ceiling_cut)]
        n_z = len(pts_z)
        if drone_xy is not None and n_z > 0:
            d2 = (pts_z[:, 0] - drone_xy[0]) ** 2 + (pts_z[:, 1] - drone_xy[1]) ** 2
            pts_z = pts_z[d2 >= self.drone_radius ** 2]

        if len(pts_z) == 0:
            self.get_logger().info(
                f'[Scan #{self.scan_count}] z=[{pts_map[:,2].min():.2f}..{pts_map[:,2].max():.2f}] '
                f'fz={floor_z:.2f} raw={n_raw} z_ok=0'
            )
            self.publish_all_markers()
            return

        cols = np.floor((pts_z[:, 0] - ox) / res).astype(np.int32)
        rows = np.floor((pts_z[:, 1] - oy) / res).astype(np.int32)
        in_bounds = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        pts_in = pts_z[in_bounds]
        cols, rows = cols[in_bounds], rows[in_bounds]

        # 4) Known mapped free space + away from 2D & 3D walls
        known_free = (self.grid[rows, cols] >= 0) & (self.grid[rows, cols] < 50)
        far_2d = self.wall_dist[rows, cols] >= self.wall_margin
        far_3d = (wall_3d_dist[rows, cols] >= self.wall_3d_margin) if wall_3d_dist is not None else np.ones(len(pts_in), dtype=bool)

        pts_nw = pts_in[known_free & far_2d & far_3d]
        n_nw = len(pts_nw)
        if n_nw < self.dbscan_min_samples:
            self.get_logger().info(
                f'[Scan #{self.scan_count}] fz={floor_z:.2f} z_ok={n_z} free={int(known_free.sum())} '
                f'far2d={int((known_free & far_2d).sum())} non_wall={n_nw} | J={len(self.junctions)} S={len(self.candidates)}'
            )
            self.publish_all_markers()
            return

        vox = np.floor(pts_nw / self.voxel_size).astype(np.int32)
        _, keep_idx = np.unique(vox, axis=0, return_index=True)
        pts_vox = pts_nw[keep_idx]

        labels = DBSCAN(eps=self.dbscan_eps, min_samples=self.dbscan_min_samples).fit_predict(pts_vox)
        unique_labels = [lbl for lbl in set(labels) if lbl != -1]

        hits = rej_size = rej_flat = 0
        notes = []
        for lbl in unique_labels:
            cpts = pts_vox[labels == lbl]
            mn, mx = cpts.min(axis=0), cpts.max(axis=0)
            dx, dy, dz = float(mx[0] - mn[0]), float(mx[1] - mn[1]), float(mx[2] - mn[2])
            longest_xy, shortest_xy = max(dx, dy), min(dx, dy)

            if not (0.10 <= dz <= 0.95 and 0.28 <= longest_xy <= 2.00 and shortest_xy >= 0.09):
                rej_size += 1
                notes.append(f'sz({dx:.2f}x{dy:.2f}x{dz:.2f})')
                continue

            evals = np.linalg.eigvalsh(np.cov(cpts.T))
            l1, l2, l3 = max(float(evals[2]), 1e-9), max(float(evals[1]), 0.0), max(float(evals[0]), 0.0)
            flatness = (l2 - l3) / l1
            if flatness >= self.max_flatness:
                rej_flat += 1
                notes.append(f'flat({flatness:.2f})')
                continue

            center = ((mn[0] + mx[0]) * 0.5, (mn[1] + mx[1]) * 0.5, (mn[2] + mx[2]) * 0.5)
            hits += 1
            self._merge_candidate(center, (dx, dy, dz), flatness, len(cpts))

        note_str = (' [' + ', '.join(notes[:4]) + ']') if notes else ''
        self.get_logger().info(
            f'[Scan #{self.scan_count}] non_wall={n_nw} clusters={len(unique_labels)} hits={hits} '
            f'(rej_size={rej_size}, rej_flat={rej_flat}){note_str} | J={len(self.junctions)} S={len(self.candidates)}'
        )
        self.publish_all_markers()

    def publish_all_markers(self):
        now = self.get_clock().now().to_msg()

        if self.candidates:
            arr = MarkerArray()
            for idx, c in enumerate(self.candidates):
                box = Marker()
                box.header.frame_id = 'map'
                box.header.stamp = now
                box.ns = 'survivor_boxes'
                box.id = idx
                box.type = Marker.CUBE
                box.action = Marker.ADD
                box.pose.position.x, box.pose.position.y, box.pose.position.z = float(c['cx']), float(c['cy']), float(c['cz'])
                box.pose.orientation.w = 1.0
                box.scale.x = max(float(c['dx']), 0.30)
                box.scale.y = max(float(c['dy']), 0.30)
                box.scale.z = max(float(c['dz']), 0.25)
                box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.1, 0.1, 0.85
                arr.markers.append(box)

                txt = Marker()
                txt.header.frame_id = 'map'
                txt.header.stamp = now
                txt.ns = 'survivor_labels'
                txt.id = 1000 + idx
                txt.type = Marker.TEXT_VIEW_FACING
                txt.action = Marker.ADD
                txt.pose.position.x = float(c['cx'])
                txt.pose.position.y = float(c['cy'])
                txt.pose.position.z = float(c['cz'] + max(c['dz'], 0.30) * 0.5 + 0.40)
                txt.pose.orientation.w = 1.0
                txt.scale.z = 0.35
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 1.0
                txt.text = f"S{idx + 1} ({c['cx']:.1f},{c['cy']:.1f})"
                arr.markers.append(txt)
            self.marker_pub.publish(arr)

        if self.junctions:
            jarr = MarkerArray()
            for idx, j in enumerate(self.junctions):
                cyl = Marker()
                cyl.header.frame_id = 'map'
                cyl.header.stamp = now
                cyl.ns = 'junction_zones'
                cyl.id = idx
                cyl.type = Marker.CYLINDER
                cyl.action = Marker.ADD
                cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z = j['x'], j['y'], 0.05
                cyl.pose.orientation.w = 1.0
                cyl.scale.x, cyl.scale.y, cyl.scale.z = 0.70, 0.70, 0.08
                cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = 0.1, 0.95, 0.25, 0.65
                jarr.markers.append(cyl)

                lbl = Marker()
                lbl.header.frame_id = 'map'
                lbl.header.stamp = now
                lbl.ns = 'junction_labels'
                lbl.id = 2000 + idx
                lbl.type = Marker.TEXT_VIEW_FACING
                lbl.action = Marker.ADD
                lbl.pose.position.x, lbl.pose.position.y, lbl.pose.position.z = j['x'], j['y'], 1.45
                lbl.pose.orientation.w = 1.0
                lbl.scale.z = 0.35
                lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 0.2, 1.0, 0.35, 1.0
                lbl.text = f"J{idx + 1}"
                jarr.markers.append(lbl)
            self.junction_pub.publish(jarr)


def main(args=None):
    rclpy.init(args=args)
    node = NonWallDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
