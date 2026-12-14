"""NIDAR AirMouse Autonomous Maze Explorer (drop-in replacement for frontier_explorer.py).

Design grounded in:
- Yamauchi (1997) Frontier-Based Exploration & Wavefront Frontier Detection (WFD):
  extracts only *reachable* frontiers inside known free space (never behind walls).
- Median-point cluster targeting (avoids centroids falling inside unknown walls/obstacles).
- Centerline / Medial-Axis A* planning (distance-transform wall-clearance cost keeps
  paths centered in 1 m x 1 m corridors and swings wide around 90-degree corners).
- FUEL-inspired forward-momentum scoring to prevent oscillation at junctions.
- Holonomic velocity control (wz=0.0 in 1 m corridors for 360-deg LiDAR) with
  corridor-centering feedback, acceleration limiting, and a 360-deg safety shield
  that automatically enforces stop_dist > scan.range_min.
- Return-home fallback with relaxed inflation so the drone can always exit through
  the shared 1 m entry/exit doorway.

Drop-in compatible with nidar_auto mission_manager.py.
"""

import heapq
import math
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool
    import tf2_ros
    _HAS_ROS = True
except ImportError:
    _HAS_ROS = False
    Node = object

from scipy import ndimage

# 8-connected neighbor offsets: (dy, dx, step_cost)
NB8 = [
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
]


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# Pure-NumPy/SciPy planning core (testable offline without ROS 2)
# ---------------------------------------------------------------------------

def build_traversability(
    grid: np.ndarray,
    res: float,
    inflate: float,
    allow_unknown_clearance: bool = False,
    start_cell=None,
    start_escape_radius: float = 0.45,
):
    """Return (traversable_mask, dist_to_wall_meters).

    During EXPLORE, unknown cells (-1) are treated as walls for clearance so
    paths swing safely away from unseen 90-degree corners.
    During RETURN, allow_unknown_clearance=True avoids getting trapped by
    sparse SLAM gaps near the exit doorway.
    """
    free = (grid == 0)
    # Obstacle clearance uses (grid < 50) so frontiers at open corridor ends are not eroded away.
    dist_occ = ndimage.distance_transform_edt(grid < 50) * res
    # Cost distance also penalizes proximity to unknown cells during EXPLORE so A* swings wide around blind corners.
    dist = dist_occ if allow_unknown_clearance else (ndimage.distance_transform_edt(free) * res)

    trav = free & (dist_occ >= inflate)

    if start_cell is not None:
        h, w = grid.shape
        sx, sy = start_cell
        r = max(1, int(start_escape_radius / res))
        y0, y1 = max(0, sy - r), min(h, sy + r + 1)
        x0, x1 = max(0, sx - r), min(w, sx + r + 1)
        trav[y0:y1, x0:x1] |= (grid[y0:y1, x0:x1] < 50)

    return trav, dist


def extract_reachable_frontier_medians(
    grid: np.ndarray,
    trav: np.ndarray,
    res: float,
    ox: float,
    oy: float,
    start_cell,
    min_frontier_cells: int = 5,
    entry_pose=None,
    entry_behind_cut: float = -0.25,
    max_arena_dist: float = 16.5,
    blacklist_xy=None,
    blacklist_radius: float = 0.65,
):
    """Wavefront Frontier Detection (WFD) over reachable traversable cells.

    Returns a list of dicts: {'cx': int, 'cy': int, 'x': float, 'y': float, 'size': int}
    using the *median* cell of each connected frontier cluster (safer than centroid).
    """
    h, w = grid.shape
    sx, sy = start_cell
    if not (0 <= sx < w and 0 <= sy < h):
        return []

    # Connected component of reachable traversable space containing start_cell
    lab_reach, _ = ndimage.label(trav, structure=np.ones((3, 3), dtype=np.int8))
    start_lbl = lab_reach[sy, sx]
    if start_lbl == 0:
        return []
    reachable = (lab_reach == start_lbl)

    # Frontiers: reachable free cells touching at least one unknown (-1) cell
    front = (grid == 0) & reachable & ndimage.binary_dilation(grid == -1, structure=np.ones((3, 3), dtype=bool))

    # Mask outside-world frontiers behind the maze entrance + outside 15 m x 15 m arena
    if entry_pose is not None:
        ex, ey, eyaw = entry_pose
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        along = (xs[None, :] - ex) * math.cos(eyaw) + (ys[:, None] - ey) * math.sin(eyaw)
        radial = np.hypot(xs[None, :] - ex, ys[:, None] - ey)
        front[(along < entry_behind_cut) | (radial > max_arena_dist)] = False

    lab_f, n_f = ndimage.label(front, structure=np.ones((3, 3), dtype=np.int8))
    blacklist_xy = blacklist_xy or []
    candidates = []

    for i in range(1, n_f + 1):
        ys, xs = np.where(lab_f == i)
        sz = len(xs)
        if sz < min_frontier_cells:
            continue
        # Pick the cluster point closest to its median (guaranteed traversable & valid)
        mx, my = float(np.median(xs)), float(np.median(ys))
        idx = int(np.argmin((xs - mx) ** 2 + (ys - my) ** 2))
        cx, cy = int(xs[idx]), int(ys[idx])
        wx = ox + (cx + 0.5) * res
        wy = oy + (cy + 0.5) * res
        if any(math.hypot(wx - bx, wy - by) <= blacklist_radius for bx, by in blacklist_xy):
            continue
        candidates.append({'cx': cx, 'cy': cy, 'x': wx, 'y': wy, 'size': sz})

    return candidates


def centerline_astar(
    trav: np.ndarray,
    dist_m: np.ndarray,
    res: float,
    ox: float,
    oy: float,
    start_cell,
    goal_cell,
    wall_weight: float = 0.22,
):
    """A* search with medial-axis wall-clearance penalty.

    Cost per step = geometric_step + wall_weight / max(dist_to_wall, 0.08).
    Produces paths anchored along the centerline of 1 m corridors.
    """
    h, w = trav.shape
    sx, sy = start_cell
    gx, gy = max(0, min(w - 1, goal_cell[0])), max(0, min(h - 1, goal_cell[1]))

    if not trav[gy, gx]:
        ys, xs = np.where(trav)
        if len(xs) == 0:
            return None
        idx = int(np.argmin((xs - gx) ** 2 + (ys - gy) ** 2))
        gx, gy = int(xs[idx]), int(ys[idx])

    s = sy * w + sx
    t = gy * w + gx
    if s == t:
        return None

    tv = trav.ravel().tolist()
    dv = dist_m.ravel().tolist()
    gscore = {s: 0.0}
    parent = {s: -1}
    pq = [(math.hypot(gx - sx, gy - sy), 0.0, s)]
    found = None

    while pq:
        _, gc, c = heapq.heappop(pq)
        if c == t:
            found = c
            break
        if gc > gscore.get(c, 1e18):
            continue
        cy, cx = divmod(c, w)
        for dy, dx, step in NB8:
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < h and 0 <= nx < w:
                n = ny * w + nx
                if not tv[n]:
                    continue
                clearance_pen = wall_weight / max(dv[n], 0.08)
                ng = gc + step + clearance_pen
                if ng < gscore.get(n, 1e18):
                    gscore[n] = ng
                    parent[n] = c
                    heapq.heappush(pq, (ng + math.hypot(gx - nx, gy - ny), ng, n))

    if found is None:
        return None

    path = []
    c = found
    while c != -1:
        cy, cx = divmod(c, w)
        path.append((ox + (cx + 0.5) * res, oy + (cy + 0.5) * res))
        c = parent[c]
    path.reverse()
    return path


def apply_safety_shield(
    bx: float,
    by: float,
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    cfg_stop_dist: float,
    cfg_slow_dist: float,
    center_gain: float,
    max_speed: float,
):
    """Corridor-centering + 360-deg safety shield strictly respecting range_min."""
    stop = max(cfg_stop_dist, range_min + 0.12)
    slow = max(cfg_slow_dist, stop + 0.15)

    l_min = r_min = min_r = 99.0
    min_a = 0.0

    for k, rg in enumerate(ranges):
        if not math.isfinite(rg) or rg < range_min:
            continue
        a = wrap_angle(angle_min + k * angle_increment)
        if rg < min_r:
            min_r, min_a = rg, a
        if 0.65 < a < 2.25:
            l_min = min(l_min, rg)
        elif -2.25 < a < -0.65:
            r_min = min(r_min, rg)

    # Gentle corridor-centering when inside a narrow (~1 m) hallway
    if l_min < 0.95 and r_min < 0.95:
        vy_corr = max(-0.08, min(0.08, center_gain * (l_min - r_min)))
        by += vy_corr

    # 360-degree radial shield against the closest obstacle hit
    if min_r < slow:
        cx, cy = math.cos(min_a), math.sin(min_a)
        toward = bx * cx + by * cy
        if min_r < stop:
            if toward > 0.0:
                bx -= toward * cx
                by -= toward * cy
            push = min(0.18, 0.9 * (stop - min_r))
            bx -= push * cx
            by -= push * cy
        elif toward > 0.0:
            scale = max(0.25, (min_r - stop) / (slow - stop))
            bx -= (1.0 - scale) * toward * cx
            by -= (1.0 - scale) * toward * cy

    sp = math.hypot(bx, by)
    if sp > max_speed and sp > 1e-6:
        bx *= max_speed / sp
        by *= max_speed / sp

    return bx, by, min_r


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

class Explorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        defaults = dict(
            max_speed=0.25,          # m/s (safe indoor pace for Iris & Mark 4 7-inch)
            max_accel=0.40,          # m/s^2 smooth velocity ramp
            inflate=0.30,            # m (tight enough for 1 m corridors, wide enough to clear walls)
            return_inflate=0.22,     # m fallback for exiting the 1 m doorway
            look_ahead=0.35,         # m pure-pursuit target distance
            min_frontier=5,          # minimum cells per frontier cluster
            stuck_time=12.0,         # s before blacklisting unreachable/stuck goal
            stuck_dist=0.20,         # m progress required to reset stuck timer
            stop_dist=0.45,          # m hard-stop envelope (auto-clamped > range_min + 0.12)
            slow_dist=0.65,          # m slowdown envelope
            center_gain=0.25,        # side-wall balance gain in 1 m corridors
            wall_weight=0.22,        # centerline A* wall-proximity penalty weight
            blacklist_radius=0.65,   # m radius around blacklisted goals
            none_cycles=6,           # consecutive empty planning cycles before done
            max_arena_dist=16.5,     # m max radius from entry (15 m x 15 m arena diagonal)
            goal_match_dist=0.40,    # m hysteresis radius for keeping current goal
            momentum_bonus=0.60,     # m equivalent discount for frontiers ahead of motion
        )
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value

        self.grid = None
        self.res, self.ox, self.oy = 0.05, 0.0, 0.0
        self.scan = None
        self.enabled = False
        self.done = False
        self.override = None
        self.entry = None
        self.path = None
        self.goal_xy = None
        self.black = []
        self.none_count = 0
        self.ref = None
        self.last_bx = self.last_by = 0.0
        self.last_log = 0.0
        self.last_min_r = 99.0

        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)

        qm = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qm)
        self.create_subscription(LaserScan, '/scan_2d', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Bool, '/explore/enable', lambda m: setattr(self, 'enabled', m.data), 10)
        self.create_subscription(PoseStamped, '/explore/goal', self.on_goal, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/explore/cmd_vel', 10)
        self.done_pub = self.create_publisher(Bool, '/explore/done', 10)
        self.reach_pub = self.create_publisher(Bool, '/explore/reached', 10)

        self.create_timer(1.0, self.plan)
        self.create_timer(0.1, self.control)
        self.get_logger().info('NIDAR Maze Explorer ready (WFD + Centerline A* + 360-deg Shield)')

    def on_map(self, msg):
        self.grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y

    def on_goal(self, msg):
        self.override = (msg.pose.position.x, msg.pose.position.y)

    def get_pose(self):
        try:
            T = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = T.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return T.transform.translation.x, T.transform.translation.y, yaw

    def w2c(self, x: float, y: float):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def plan(self):
        if not self.enabled or self.grid is None or (self.done and self.override is None):
            return
        pose = self.get_pose()
        if pose is None:
            return
        if self.entry is None and self.override is None:
            self.entry = pose
            self.get_logger().info(f'Entry reference locked at x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.1f}deg')

        x, y, _ = pose
        h, w = self.grid.shape
        sx, sy = self.w2c(x, y)
        if not (0 <= sx < w and 0 <= sy < h):
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.ref is None or math.hypot(x - self.ref[1], y - self.ref[2]) > self.P('stuck_dist'):
            self.ref = (now, x, y)
        elif self.path and now - self.ref[0] > self.P('stuck_time') and self.override is None:
            self.get_logger().warn('Stuck timeout: blacklisting current frontier')
            if self.goal_xy is not None:
                self.black.append(self.goal_xy)
            self.goal_xy = self.path = None
            self.ref = (now, x, y)

        is_return = self.override is not None
        inf = self.P('return_inflate') if is_return else self.P('inflate')
        trav, dist_m = build_traversability(
            self.grid, self.res, inf, allow_unknown_clearance=is_return, start_cell=(sx, sy)
        )

        # RETURN-TO-HOME mode
        if is_return:
            if math.hypot(x - self.override[0], y - self.override[1]) < 0.45:
                self.reach_pub.publish(Bool(data=True))
                self.path = None
                return
            gc = self.w2c(*self.override)
            self.path = centerline_astar(
                trav, dist_m, self.res, self.ox, self.oy, (sx, sy), gc, self.P('wall_weight')
            )
            return

        # EXPLORE mode: Wavefront Frontier Detection
        cands = extract_reachable_frontier_medians(
            self.grid, trav, self.res, self.ox, self.oy, (sx, sy),
            min_frontier_cells=int(self.P('min_frontier')),
            entry_pose=self.entry,
            max_arena_dist=float(self.P('max_arena_dist')),
            blacklist_xy=self.black,
            blacklist_radius=float(self.P('blacklist_radius')),
        )

        if not cands:
            self.none_count += 1
            self.path = self.goal_xy = None
            if self.none_count >= self.P('none_cycles'):
                self.done = True
                self.get_logger().info('No reachable frontiers left: exploration complete')
                self.done_pub.publish(Bool(data=True))
            return

        self.none_count = 0

        # Goal hysteresis + forward-momentum scoring (reduces junction flip-flopping)
        chosen = None
        if self.goal_xy is not None:
            near = [
                c for c in cands
                if math.hypot(c['x'] - self.goal_xy[0], c['y'] - self.goal_xy[1]) <= self.P('goal_match_dist')
            ]
            if near:
                chosen = min(near, key=lambda c: math.hypot(c['x'] - self.goal_xy[0], c['y'] - self.goal_xy[1]))

        if chosen is None:
            v_mag = math.hypot(self.last_bx, self.last_by)
            mv_dir = (self.last_bx / v_mag, self.last_by / v_mag) if v_mag > 0.05 else None
            mb = self.P('momentum_bonus')

            def score(c):
                d = math.hypot(c['x'] - x, c['y'] - y)
                bonus = 0.0
                if mv_dir is not None and d > 0.1:
                    align = ((c['x'] - x) * mv_dir[0] + (c['y'] - y) * mv_dir[1]) / d
                    if align > 0.0:
                        bonus = mb * align
                return d - bonus

            chosen = min(cands, key=score)

        self.goal_xy = (chosen['x'], chosen['y'])
        self.path = centerline_astar(
            trav, dist_m, self.res, self.ox, self.oy,
            (sx, sy), (chosen['cx'], chosen['cy']), self.P('wall_weight')
        )

    def control(self):
        if not self.enabled or (self.done and self.override is None):
            return
        pose = self.get_pose()
        if pose is None or self.scan is None:
            return
        x, y, yaw = pose

        vx = vy = 0.0
        if self.path and len(self.path) > 1:
            dists = [math.hypot(px - x, py - y) for px, py in self.path]
            i = int(np.argmin(dists))
            tgt, acc = self.path[-1], 0.0
            la = self.P('look_ahead')
            for j in range(i, len(self.path) - 1):
                acc += math.hypot(self.path[j + 1][0] - self.path[j][0], self.path[j + 1][1] - self.path[j][1])
                if acc >= la:
                    tgt = self.path[j + 1]
                    break
            dx, dy = tgt[0] - x, tgt[1] - y
            d = math.hypot(dx, dy)
            if d > 0.05:
                sp = self.P('max_speed') * min(1.0, max(0.35, d / 0.45))
                vx, vy = sp * dx / d, sp * dy / d

        # Rotate world velocity into base_link (FLU)
        bx = math.cos(yaw) * vx + math.sin(yaw) * vy
        by = -math.sin(yaw) * vx + math.cos(yaw) * vy

        # Corridor centering + 360-deg range_min-safe shield
        s = self.scan
        bx, by, min_r = apply_safety_shield(
            bx, by, s.ranges, s.angle_min, s.angle_increment, s.range_min,
            self.P('stop_dist'), self.P('slow_dist'), self.P('center_gain'), self.P('max_speed')
        )
        self.last_min_r = min_r

        # Smooth acceleration limiter (10 Hz -> dt = 0.1 s)
        dv = self.P('max_accel') * 0.1
        dbx, dby = bx - self.last_bx, by - self.last_by
        dmag = math.hypot(dbx, dby)
        if dmag > dv and dmag > 1e-6:
            bx = self.last_bx + dbx * dv / dmag
            by = self.last_by + dby * dv / dmag
        self.last_bx, self.last_by = bx, by

        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(bx)
        m.twist.linear.y = float(by)
        m.twist.angular.z = 0.0  # holonomic: no CW/CCW oscillation in 1 m corridors
        self.cmd_pub.publish(m)

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_log > 3.0:
            self.last_log = now
            mode = 'RETURN' if self.override is not None else 'EXPLORE'
            npts = len(self.path) if self.path else 0
            self.get_logger().info(f'mode={mode} path_pts={npts} min_r={min_r:.2f}m cmd=({bx:.2f},{by:.2f})')


def main():
    rclpy.init()
    rclpy.spin(Explorer())