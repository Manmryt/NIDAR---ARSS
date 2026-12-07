"""Frontier exploration on /map: BFS over inflated free space to nearest frontier, pure-pursuit velocity
commands in base_link frame, lidar repulsion, stuck blacklist. Also supports goto (return home) via /explore/goal."""
import math
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from scipy import ndimage
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped, PoseStamped
from std_msgs.msg import Bool
import tf2_ros

NB = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Explorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        for k, v in dict(max_speed=0.5, inflate=0.35, look_ahead=0.7, min_frontier=5, stuck_time=10.0,
                         stuck_dist=0.2, reach_dist=0.5, slow_dist=0.8, stop_dist=0.4,
                         blacklist_radius=0.6, none_cycles=5, rep_gain=0.6).items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value
        self.grid = None
        self.res = 0.05
        self.ox = self.oy = 0.0
        self.scan = None
        self.enabled = False
        self.override = None
        self.path = None
        self.goal_cell = None
        self.black = []
        self.none_count = 0
        self.done = False
        self.ref = None  # (t, x, y) for stuck detection
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        qm = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qm)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Bool, '/explore/enable', self.on_enable, 10)
        self.create_subscription(PoseStamped, '/explore/goal', self.on_goal, 10)
        self.cmd = self.create_publisher(TwistStamped, '/explore/cmd_vel', 10)
        self.pdone = self.create_publisher(Bool, '/explore/done', 10)
        self.preach = self.create_publisher(Bool, '/explore/reached', 10)
        self.create_timer(1.0, self.plan)
        self.create_timer(0.1, self.control)

    # ---------- callbacks ----------
    def on_map(self, m):
        self.grid = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        self.res = m.info.resolution
        self.ox, self.oy = m.info.origin.position.x, m.info.origin.position.y

    def on_enable(self, m):
        self.enabled = m.data

    def on_goal(self, m):
        self.override = (m.pose.position.x, m.pose.position.y)

    # ---------- helpers ----------
    def pose(self):
        try:
            T = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = T.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return T.transform.translation.x, T.transform.translation.y, yaw

    def w2c(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def c2w(self, cx, cy):
        return self.ox + (cx + 0.5) * self.res, self.oy + (cy + 0.5) * self.res

    def bfs(self, trav, start, targets):
        h, w = trav.shape
        tf_, tv = targets.ravel().tolist(), trav.ravel().tolist()
        seen = bytearray(h * w)
        par = [-1] * (h * w)
        s = start[1] * w + start[0]
        seen[s] = 1
        q = deque([s])
        end = None
        while q:
            c = q.popleft()
            if c != s and tf_[c]:
                end = c
                break
            cy, cx = divmod(c, w)
            for dy, dx in NB:
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < h and 0 <= nx < w:
                    n = ny * w + nx
                    if not seen[n] and tv[n]:
                        seen[n] = 1
                        par[n] = c
                        q.append(n)
        if end is None:
            return None
        cells = []
        c = end
        while c != -1:
            cells.append(divmod(c, w)[::-1])
            c = par[c]
        return cells[::-1]

    # ---------- planning (1 Hz) ----------
    def plan(self):
        if not self.enabled or self.grid is None or self.done:
            return
        pose = self.pose()
        if pose is None:
            return
        x, y, _ = pose
        g = self.grid
        h, w = g.shape
        sx, sy = self.w2c(x, y)
        if not (0 <= sx < w and 0 <= sy < h):
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        # stuck detection
        if self.ref is None or math.hypot(x - self.ref[1], y - self.ref[2]) > self.P('stuck_dist'):
            self.ref = (now, x, y)
        elif self.path and now - self.ref[0] > self.P('stuck_time') and self.override is None:
            self.get_logger().warn('stuck: blacklisting frontier')
            if self.goal_cell:
                self.black.append(self.goal_cell)
            self.goal_cell, self.path, self.ref = None, None, (now, x, y)

        free = g == 0
        dist = ndimage.distance_transform_edt(g < 50) * self.res
        trav = free & (dist >= self.P('inflate'))
        r = int(0.3 / self.res)
        y0, y1, x0, x1 = max(0, sy - r), min(h, sy + r + 1), max(0, sx - r), min(w, sx + r + 1)
        trav[y0:y1, x0:x1] |= free[y0:y1, x0:x1]

        if self.override is not None:  # goto mode
            gx, gy = self.w2c(*self.override)
            if math.hypot(x - self.override[0], y - self.override[1]) < 0.4:
                self.preach.publish(Bool(data=True))
                self.path = None
                return
            tgt = np.zeros_like(trav)
            rr = int(0.5 / self.res)
            tgt[max(0, gy - rr):gy + rr + 1, max(0, gx - rr):gx + rr + 1] = True
            tgt &= trav
            cells = self.bfs(trav, (sx, sy), tgt)
            self.path = [self.c2w(*c) for c in cells] if cells else None
            return

        front = trav & ndimage.binary_dilation(g == -1)
        lab, n = ndimage.label(front, structure=np.ones((3, 3)))
        keep = np.zeros_like(front)
        if n:
            sizes = ndimage.sum(front, lab, range(1, n + 1))
            ok = [i + 1 for i, s in enumerate(sizes) if s >= self.P('min_frontier')]
            keep = np.isin(lab, ok)
        br = int(self.P('blacklist_radius') / self.res)
        for bx, by in self.black:
            keep[max(0, by - br):by + br + 1, max(0, bx - br):bx + br + 1] = False

        cells = None
        if self.goal_cell and keep[self.goal_cell[1], self.goal_cell[0]]:
            one = np.zeros_like(keep)
            one[self.goal_cell[1], self.goal_cell[0]] = True
            cells = self.bfs(trav, (sx, sy), one)
        if cells is None:
            cells = self.bfs(trav, (sx, sy), keep)
        if cells is None:
            self.none_count += 1
            self.path, self.goal_cell = None, None
            if self.none_count >= self.P('none_cycles'):
                self.done = True
                self.get_logger().info('no frontiers left: exploration complete')
                self.pdone.publish(Bool(data=True))
            return
        self.none_count = 0
        self.goal_cell = cells[-1]
        self.path = [self.c2w(*c) for c in cells]

    # ---------- control (10 Hz) ----------
    def control(self):
        if not self.enabled or self.done and self.override is None:
            return
        pose = self.pose()
        if pose is None or self.scan is None:
            return
        x, y, yaw = pose
        vx = vy = wz = 0.0
        if self.path and len(self.path) > 1:
            d = [math.hypot(px - x, py - y) for px, py in self.path]
            i = int(np.argmin(d))
            tgt, acc = self.path[-1], 0.0
            for j in range(i, len(self.path) - 1):
                acc += math.hypot(self.path[j + 1][0] - self.path[j][0], self.path[j + 1][1] - self.path[j][1])
                if acc >= self.P('look_ahead'):
                    tgt = self.path[j + 1]
                    break
            dx, dy = tgt[0] - x, tgt[1] - y
            dist = math.hypot(dx, dy)
            remaining = sum(d[i:i + 1]) + sum(math.hypot(self.path[k + 1][0] - self.path[k][0],
                                                       self.path[k + 1][1] - self.path[k][1])
                                             for k in range(i, len(self.path) - 1))
            if dist > 0.05:
                speed = self.P('max_speed') * min(1.0, max(0.3, remaining))
                err = wrap(math.atan2(dy, dx) - yaw)
                wz = max(-1.0, min(1.0, 1.5 * err))
                if abs(err) > 0.8:
                    speed *= 0.2
                vx, vy = speed * dx / dist, speed * dy / dist
        else:
            wz = 0.4  # no path yet: slow spin to reveal map
        # to body frame
        bx = math.cos(yaw) * vx + math.sin(yaw) * vy
        by = -math.sin(yaw) * vx + math.cos(yaw) * vy
        # lidar repulsion + hard stop
        s = self.scan
        rx = ry = 0.0
        sd, stop = self.P('slow_dist'), self.P('stop_dist')
        vang = math.atan2(by, bx)
        near = 99.0
        for k, rg in enumerate(s.ranges):
            if not math.isfinite(rg) or rg < s.range_min:
                continue
            a = s.angle_min + k * s.angle_increment
            if rg < sd:
                wgt = (sd - rg) / sd * s.angle_increment * self.P('rep_gain')
                rx -= wgt * math.cos(a)
                ry -= wgt * math.sin(a)
            if abs(wrap(a - vang)) < 0.45:
                near = min(near, rg)
        bx, by = bx + rx, by + ry
        if near < stop and (bx * math.cos(vang) + by * math.sin(vang)) > 0:
            bx, by = rx, ry
        sp = math.hypot(bx, by)
        if sp > self.P('max_speed'):
            bx, by = bx * self.P('max_speed') / sp, by * self.P('max_speed') / sp
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = bx, by, wz
        self.cmd.publish(m)


def main():
    rclpy.init()
    rclpy.spin(Explorer())
