#!/usr/bin/env python3
import heapq, math
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import tf2_ros


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def dilate_once(mask):
    p = np.pad(mask, 1, mode='constant', constant_values=False)
    return (p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:] |
            p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:] |
            p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:])


class HolonomicMazeExplorer(Node):
    def __init__(self):
        super().__init__('autonomous_maze_explorer')
        self.declare_parameter('max_speed', 0.85)
        self.declare_parameter('lookahead_m', 0.85)
        self.declare_parameter('skip_entry', False)
        self.declare_parameter('entry_dx', 0.0)
        self.declare_parameter('entry_dy', 1.45)
        self.declare_parameter('arena_min_dy', 0.85)
        self.declare_parameter('arena_max_dy', 16.5)
        self.declare_parameter('arena_half_x', 15.5)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan_2d', self.scan_cb, 10)
        self.create_subscription(Bool, '/hold_for_scan', self.hold_cb, 10)

        self.map_msg, self.grid, self.hold_for_scan, self.last_scan_ns = None, None, False, 0
        self.clearances = [(math.cos(k * math.pi / 4.0), math.sin(k * math.pi / 4.0), 5.0) for k in range(8)]
        self.open_vec = (0.0, 1.0)
        self.state, self.home_xy, self.entry_xy, self.home_z = 'WAIT_TF', None, None, None
        self.current_goal, self.path_world, self.blacklist, self.visited_pts = None, [], [], []
        self.no_frontier_count, self.retried_bl, self.last_plan_ns, self.last_wait_log = 0, False, 0, 0
        self.last_move_xy, self.last_move_ns = None, 0
        self.prev_ns, self.goal_active_ns, self.goal_timeout_ns, self.goal_stucks = 0, 0, int(45.0 * 1e9), 0
        self.escape_until_ns, self.escape_vec, self.last_diag = 0, (0.0, 0.0), (0, 0, 0)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('HolonomicMazeExplorer v5 ready (Wavefront + Safe Vantage Pull-Back).')

    def map_cb(self, msg):
        self.map_msg = msg

    def hold_cb(self, msg):
        if msg.data and not self.hold_for_scan:
            self.get_logger().info('Hover-pause: 3D servo survivor scan in progress...')
        elif not msg.data and self.hold_for_scan:
            self.get_logger().info('3D scan finished: resuming exploration.')
        self.hold_for_scan = bool(msg.data)

    def scan_cb(self, msg):
        self.last_scan_ns = self.get_clock().now().nanoseconds
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        rmin = max(msg.range_min + 0.01, 0.21)
        too_close = np.isneginf(ranges) | (np.isfinite(ranges) & (ranges <= rmin))
        valid = np.isfinite(ranges) & (ranges > rmin) & (ranges < msg.range_max)

        def sec_clr(center, half_deg):
            diff = np.abs(np.arctan2(np.sin(angles - center), np.cos(angles - center)))
            in_sec = diff <= math.radians(half_deg)
            if np.any(in_sec & too_close):
                return 0.15
            sel = in_sec & valid
            return float(np.percentile(ranges[sel], 15)) if np.any(sel) else 5.0

        self.clearances = [(math.cos(k * math.pi / 4.0), math.sin(k * math.pi / 4.0), sec_clr(k * math.pi / 4.0, 18.0))
                           for k in range(8)]
        best_a, best_c = 0.0, -1.0
        for k in range(16):
            a = -math.pi + k * (2.0 * math.pi / 16.0)
            c = sec_clr(a, 16.0)
            if c > best_c:
                best_c, best_a = c, a
        self.open_vec = (math.cos(best_a), math.sin(best_a))

    def _get_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            t = tf.transform.translation
            return t.x, t.y, t.z, yaw_from_quat(tf.transform.rotation)
        except Exception:
            return None

    def _hold_hover(self, pose):
        cmd = Twist()
        if pose is not None:
            _, _, pz, pyaw = pose
            tz = self.home_z if self.home_z is not None else pz
            cmd.linear.z = max(-0.30, min(0.30, 1.5 * (tz - pz)))
            cmd.angular.z = max(-0.70, min(0.70, 1.5 * wrap_angle(-pyaw)))
        self.cmd_pub.publish(cmd)

    def _build_grid(self):
        m = self.map_msg
        h2, w2 = m.info.height // 2, m.info.width // 2
        if h2 < 4 or w2 < 4:
            return None
        raw = np.asarray(m.data, dtype=np.int16).reshape((m.info.height, m.info.width))
        blocks = raw[:h2 * 2, :w2 * 2].reshape(h2, 2, w2, 2)
        occ = (blocks >= 70).any(axis=(1, 3))
        free = ((blocks >= 0) & (blocks < 70)).any(axis=(1, 3)) & (~occ)
        unk = (~occ) & (~free)
        wall_dist = np.full((h2, w2), 6, dtype=np.int8)
        cur = occ.copy()
        wall_dist[cur] = 0
        for d in range(1, 6):
            nxt = dilate_once(cur)
            wall_dist[nxt & (~cur)] = d
            cur = nxt
        cost_lut = np.array([1e5, 250.0, 25.0, 4.0, 1.5, 1.0, 1.0], dtype=np.float32)
        cost = cost_lut[wall_dist]
        up = np.pad(unk, 1, mode='constant', constant_values=True)
        adj_unk = up[:-2, 1:-1] | up[2:, 1:-1] | up[1:-1, :-2] | up[1:-1, 2:]
        self.grid = {'w': w2, 'h': h2, 'res': m.info.resolution * 2.0,
                     'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y,
                     'occ': occ, 'free': free, 'wall_dist': wall_dist, 'cost': cost,
                     'fmask': free & adj_unk}
        return self.grid

    def _w2c(self, g, x, y):
        return int(math.floor((x - g['ox']) / g['res'])), int(math.floor((y - g['oy']) / g['res']))

    def _c2w(self, g, c, r):
        return g['ox'] + (c + 0.5) * g['res'], g['oy'] + (r + 0.5) * g['res']

    def _snap_free(self, g, c, r, min_wd=2):
        w, h, free, wd = g['w'], g['h'], g['free'], g['wall_dist']
        c, r = max(0, min(w - 1, c)), max(0, min(h - 1, r))
        for req in (min_wd, 0):
            if free[r, c] and wd[r, c] >= req:
                return c, r
            q, seen = deque([(c, r, 0)]), {(c, r)}
            while q:
                cc, cr, dist = q.popleft()
                if dist >= 10:
                    continue
                for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                    nc, nr = cc + dx, cr + dy
                    if 0 <= nc < w and 0 <= nr < h and (nc, nr) not in seen:
                        if free[nr, nc] and wd[nr, nc] >= req:
                            return nc, nr
                        seen.add((nc, nr))
                        q.append((nc, nr, dist + 1))
        return c, r

    def _los_clear(self, g, x0, y0, x1, y1):
        d = math.hypot(x1 - x0, y1 - y0)
        steps = max(2, int(d / 0.05))
        for k in range(1, steps + 1):
            t = k / steps
            if t * d < 0.14:
                continue
            c, r = self._w2c(g, x0 + t * (x1 - x0), y0 + t * (y1 - y0))
            if not (0 <= c < g['w'] and 0 <= r < g['h']) or g['wall_dist'][r, c] <= 1:
                return False
        return True

    def _dijkstra_all(self, g, start_xy, goal_xy=None):
        sc, sr = self._snap_free(g, *self._w2c(g, *start_xy), min_wd=2)
        w, h, occ, free, cost = g['w'], g['h'], g['occ'], g['free'], g['cost']
        gc, gr = self._snap_free(g, *self._w2c(g, *goal_xy), min_wd=2) if goal_xy is not None else (-1, -1)
        pq, dist, parent = [(0.0, (sc, sr))], {(sc, sr): 0.0}, {}
        nbrs = ((1,0,1.0),(-1,0,1.0),(0,1,1.0),(0,-1,1.0),(1,1,1.414),(1,-1,1.414),(-1,1,1.414),(-1,-1,1.414))
        exp = 0
        while pq and exp < 45000:
            d_cur, cur = heapq.heappop(pq)
            if d_cur > dist.get(cur, 1e18):
                continue
            exp += 1
            cx, cy = cur
            if goal_xy is not None and abs(cx - gc) <= 1 and abs(cy - gr) <= 1:
                return dist, parent, cur
            for dx, dy, sd in nbrs:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                near_s = (abs(nx - sc) <= 1 and abs(ny - sr) <= 1)
                if occ[ny, nx] and not near_s:
                    continue
                if not free[ny, nx] and not near_s and not (goal_xy is not None and abs(nx - gc) <= 1 and abs(ny - gr) <= 1):
                    continue
                if dx != 0 and dy != 0 and not near_s and (occ[cy, nx] or occ[ny, cx]):
                    continue
                nd = d_cur + sd * float(cost[ny, nx])
                if nd < dist.get((nx, ny), 1e18):
                    dist[(nx, ny)], parent[(nx, ny)] = nd, cur
                    heapq.heappush(pq, (nd, (nx, ny)))
        return dist, parent, None

    def _reconstruct(self, g, parent, cell):
        path, node = [], cell
        while node in parent:
            path.append(self._c2w(g, *node))
            node = parent[node]
        path.reverse()
        return path

    def _plan_to_point(self, g, start_xy, goal_xy):
        _, parent, hit = self._dijkstra_all(g, start_xy, goal_xy)
        return self._reconstruct(g, parent, hit) if hit is not None else None

    def _in_arena(self, wx, wy):
        hx, hy = self.home_xy
        return ((hy + self.get_parameter('arena_min_dy').value) <= wy <= (hy + self.get_parameter('arena_max_dy').value)
                and (hx - self.get_parameter('arena_half_x').value) <= wx <= (hx + self.get_parameter('arena_half_x').value))

    def _plan_best_frontier(self, g, pose, now_ns):
        px, py = pose[0], pose[1]
        self.blacklist = [(x, y, t) for (x, y, t) in self.blacklist if t > now_ns]
        dist, parent, _ = self._dijkstra_all(g, (px, py))
        fmask, wd = g['fmask'], g['wall_dist']
        fset = {(c, r) for (c, r) in dist if fmask[r, c] and self._in_arena(*self._c2w(g, c, r))}
        visited, clusters = set(), []
        for cell in fset:
            if cell in visited:
                continue
            q, comp = deque([cell]), []
            visited.add(cell)
            while q:
                cc, cr = q.popleft()
                comp.append((cc, cr))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cc + dx, cr + dy)
                        if nb in fset and nb not in visited:
                            visited.add(nb)
                            q.append(nb)
            if len(comp) >= 3:
                clusters.append(comp)
        self.last_diag = (len(dist), len(fset), len(clusters))

        best_score, best_xy, best_cell = -1.0, None, None
        for comp in clusters:
            mc = sum(p[0] for p in comp) / len(comp)
            mr = sum(p[1] for p in comp) / len(comp)
            bc, br = min(comp, key=lambda p: (p[0] - mc) ** 2 + (p[1] - mr) ** 2)
            # Pull goal back from raw frontier edge onto nearest safe corridor centerline
            v_cell, v_key = None, (1e9, 1e9)
            for req_wd in (3, 2):
                for dc in range(-6, 7):
                    for dr in range(-6, 7):
                        vc, vr = bc + dc, br + dr
                        if (vc, vr) in dist and wd[vr, vc] >= req_wd:
                            k = (dc * dc + dr * dr, -int(wd[vr, vc]))
                            if k < v_key:
                                v_key, v_cell = k, (vc, vr)
                if v_cell is not None:
                    break
            if v_cell is None:
                continue
            vx, vy = self._c2w(g, *v_cell)
            if math.hypot(vx - px, vy - py) < 0.35:
                continue
            if any(math.hypot(vx - bx, vy - by) < 0.65 for bx, by, _ in self.blacklist):
                continue
            score = (len(comp) ** 0.6) / (dist[v_cell] + 12.0)
            if self.current_goal is not None and math.hypot(vx - self.current_goal[0], vy - self.current_goal[1]) < 0.80:
                score *= 1.35
            if score > best_score:
                best_score, best_xy, best_cell = score, (vx, vy), v_cell
        if best_cell is None and self.visited_pts:
            vp = np.asarray(self.visited_pts, dtype=np.float32)
            cands = [(c, r, d_cost) for (c, r), d_cost in dist.items() if wd[r, c] >= 3 and (c % 2 == 0) and (r % 2 == 0)]
            if cands:
                pts = np.array([self._c2w(g, c, r) for c, r, _ in cands], dtype=np.float32)
                d2 = ((pts[:, None, 0] - vp[None, :, 0]) ** 2 + (pts[:, None, 1] - vp[None, :, 1]) ** 2).min(axis=1)
                best_d = 1e18
                for idx in np.where(d2 > 1.50 ** 2)[0]:
                    c, r, d_cost = cands[int(idx)]
                    vx, vy = float(pts[idx, 0]), float(pts[idx, 1])
                    if (self._in_arena(vx, vy) and math.hypot(vx - px, vy - py) >= 0.50
                            and not any(math.hypot(vx - bx, vy - by) < 0.70 for bx, by, _ in self.blacklist)):
                        if d_cost < best_d:
                            best_d, best_xy, best_cell = d_cost, (vx, vy), (c, r)
        if best_cell is None:
            return None, None
        path = self._reconstruct(g, parent, best_cell)
        return (best_xy, path) if path else (None, None)

    def _publish_path(self, pts):
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, 1.2
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.plan_pub.publish(msg)

    def _apply_cushion_and_send(self, pose, vx, vy):
        _, _, pz, pyaw = pose
        max_spd = self.get_parameter('max_speed').value
        for ca, sa, clr in self.clearances:
            if clr < 0.28:
                v_into = vx * ca + vy * sa
                if v_into > 0.0 and clr < 0.26:
                    vx -= v_into * ca
                    vy -= v_into * sa
                push = 0.75 * (0.28 - clr) / 0.10
                vx -= push * ca
                vy -= push * sa
        mag = math.hypot(vx, vy)
        if mag > max_spd:
            vx, vy = vx * max_spd / mag, vy * max_spd / mag
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = float(vx), float(vy)
        tz = self.home_z if self.home_z is not None else pz
        cmd.linear.z = float(max(-0.30, min(0.30, 1.5 * (tz - pz))))
        cmd.angular.z = float(max(-0.70, min(0.70, 1.5 * wrap_angle(-pyaw))))
        self.cmd_pub.publish(cmd)

    def _drive_holonomic(self, pose, tx, ty):
        px, py, _, pyaw = pose
        dx, dy = tx - px, ty - py
        dist = math.hypot(dx, dy)
        max_spd = self.get_parameter('max_speed').value
        spd = min(max_spd, max(0.35, 1.8 * dist)) if dist > 0.02 else 0.0
        vx_w = spd * dx / dist if dist > 0.02 else 0.0
        vy_w = spd * dy / dist if dist > 0.02 else 0.0
        c, s = math.cos(pyaw), math.sin(pyaw)
        self._apply_cushion_and_send(pose, c * vx_w + s * vy_w, -s * vx_w + c * vy_w)

    def _follow_path(self, pose):
        px, py = pose[0], pose[1]
        la = self.get_parameter('lookahead_m').value
        while len(self.path_world) > 1 and math.hypot(self.path_world[0][0] - px, self.path_world[0][1] - py) < 0.32:
            self.path_world.pop(0)
        target = self.path_world[0]
        for wx, wy in self.path_world[1:]:
            d = math.hypot(wx - px, wy - py)
            if self.grid is not None and not self._los_clear(self.grid, px, py, wx, wy):
                break
            target = (wx, wy)
            if d >= la:
                break
        self._drive_holonomic(pose, target[0], target[1])

    def control_loop(self):
        now_ns = self.get_clock().now().nanoseconds
        dt_ns = 0 if self.prev_ns == 0 else max(0, min(int(0.5e9), now_ns - self.prev_ns))
        self.prev_ns = now_ns
        pose = self._get_pose()
        scan_paused = (self.last_scan_ns > 0) and ((now_ns - self.last_scan_ns) > int(0.6 * 1e9))
        if self.hold_for_scan or scan_paused:
            self._hold_hover(pose)
            self.last_move_ns = now_ns
            return
        if pose is None or self.map_msg is None:
            if now_ns - self.last_wait_log > int(2.0 * 1e9):
                self.last_wait_log = now_ns
                self.get_logger().warn(f'Waiting: pose_ok={pose is not None}, map_ok={self.map_msg is not None}')
            self._hold_hover(pose)
            return
        px, py = pose[0], pose[1]

        if now_ns < self.escape_until_ns:
            self._apply_cushion_and_send(pose, 0.45 * self.escape_vec[0], 0.45 * self.escape_vec[1])
            self.last_move_xy, self.last_move_ns = (px, py), now_ns
            return

        if self.state in ('EXPLORE', 'RETURN_TO_ENTRY'):
            if self.last_move_xy is None or math.hypot(px - self.last_move_xy[0], py - self.last_move_xy[1]) > 0.12:
                self.last_move_xy, self.last_move_ns = (px, py), now_ns
            elif (now_ns - self.last_move_ns) > int(2.5 * 1e9):
                self.escape_until_ns = now_ns + int(0.9 * 1e9)
                self.escape_vec = self.open_vec
                self.path_world = []
                self.goal_stucks += 1
                self.get_logger().warn(f'Corner escape #{self.goal_stucks} at ({px:.2f},{py:.2f}).')
                if self.state == 'EXPLORE' and self.current_goal is not None and self.goal_stucks >= 2:
                    self.blacklist.append((self.current_goal[0], self.current_goal[1], now_ns + int(45.0 * 1e9)))
                    self.current_goal, self.goal_stucks = None, 0
                return

        if self.state == 'WAIT_TF':
            edx, edy = self.get_parameter('entry_dx').value, self.get_parameter('entry_dy').value
            if self.get_parameter('skip_entry').value:
                self.home_xy, self.home_z, self.entry_xy = (4.73, -8.25), pose[2], (4.73 + edx, -8.25 + edy)
                self.state, self.last_move_xy, self.last_move_ns = 'EXPLORE', (px, py), now_ns
                self.get_logger().info(f'Resuming inside maze from ({px:.2f}, {py:.2f})...')
            else:
                self.home_xy, self.home_z, self.entry_xy = (px, py), pose[2], (px + edx, py + edy)
                self.state, self.last_move_xy, self.last_move_ns = 'ENTER_MAZE', (px, py), now_ns
                self.get_logger().info(f'Home locked ({px:.2f}, {py:.2f}). Gliding into maze...')
        elif self.state == 'ENTER_MAZE':
            if math.hypot(self.entry_xy[0] - px, self.entry_xy[1] - py) < 0.22:
                self.state, self.last_move_xy, self.last_move_ns = 'EXPLORE', (px, py), now_ns
                self.get_logger().info('Inside entry cell! Exploring maze holonomically...')
            else:
                self._drive_holonomic(pose, self.entry_xy[0], self.entry_xy[1])
        elif self.state == 'EXPLORE':
            self.goal_active_ns += dt_ns
            if not self.visited_pts or math.hypot(px - self.visited_pts[-1][0], py - self.visited_pts[-1][1]) > 0.45:
                self.visited_pts.append((px, py))
            replan = (self.current_goal is None) or (not self.path_world)
            if self.current_goal is not None:
                dg = math.hypot(self.current_goal[0] - px, self.current_goal[1] - py)
                if dg < 0.55:
                    self.current_goal, self.goal_stucks, replan = None, 0, True
                elif self.goal_active_ns > self.goal_timeout_ns:
                    self.get_logger().warn(f'Timeout on vantage ({self.current_goal[0]:.2f},{self.current_goal[1]:.2f}); cooling down 45 s.')
                    self.blacklist.append((self.current_goal[0], self.current_goal[1], now_ns + int(45.0 * 1e9)))
                    self.current_goal, self.goal_stucks, replan = None, 0, True
            if not replan and (now_ns - self.last_plan_ns) > int(1.5 * 1e9) and self.current_goal is not None:
                g = self._build_grid()
                p = self._plan_to_point(g, (px, py), self.current_goal) if g else None
                if p:
                    self.path_world, self.last_plan_ns = p, now_ns
                    self._publish_path(p)
                else:
                    replan = True
            if replan:
                self.last_plan_ns = now_ns
                g = self._build_grid()
                goal, p = self._plan_best_frontier(g, pose, now_ns) if g else (None, None)
                if goal and p:
                    same = self.current_goal is not None and math.hypot(goal[0] - self.current_goal[0], goal[1] - self.current_goal[1]) < 0.80
                    self.current_goal, self.path_world = goal, p
                    self.goal_active_ns = 0
                    self.goal_stucks = self.goal_stucks if same else 0
                    self.goal_timeout_ns = int(max(25.0, len(p) * 0.5) * 1e9)
                    self.last_move_xy, self.last_move_ns, self.no_frontier_count, self.retried_bl = (px, py), now_ns, 0, False
                    self._publish_path(p)
                    self.get_logger().info(f'Next vantage ({goal[0]:.2f}, {goal[1]:.2f}), {len(p)} steps [clusters={self.last_diag[2]}].')
                else:
                    self._hold_hover(pose)
                    self.no_frontier_count += 1
                    if self.no_frontier_count == 12 and not self.retried_bl:
                        self.blacklist.clear()
                        self.retried_bl = True
                        self.get_logger().info(f'Retrying skipped branches (reached={self.last_diag[0]}, raw_f={self.last_diag[1]}, clusters={self.last_diag[2]})...')
                    elif self.no_frontier_count >= 25:
                        self.get_logger().info('100% reachable maze explored! Returning to exit...')
                        self.state, self.path_world = 'RETURN_TO_ENTRY', []
            else:
                self._follow_path(pose)
        elif self.state == 'RETURN_TO_ENTRY':
            if math.hypot(self.entry_xy[0] - px, self.entry_xy[1] - py) < 0.28:
                self.state = 'EXIT_GATE'
                self.get_logger().info('At gate. Exiting to launch pad...')
                return
            if not self.path_world or (now_ns - self.last_plan_ns) > int(1.5 * 1e9):
                g = self._build_grid()
                p = self._plan_to_point(g, (px, py), self.entry_xy) if g else None
                if p:
                    self.path_world, self.last_plan_ns = p, now_ns
                    self._publish_path(p)
            if self.path_world:
                self._follow_path(pose)
            else:
                self._apply_cushion_and_send(pose, 0.25 * self.open_vec[0], 0.25 * self.open_vec[1])
        elif self.state == 'EXIT_GATE':
            if math.hypot(self.home_xy[0] - px, self.home_xy[1] - py) < 0.22:
                self._hold_hover(pose)
                self.state = 'DONE'
                self.get_logger().info('MISSION COMPLETE: Arena mapped and drone exited!')
            else:
                self._drive_holonomic(pose, self.home_xy[0], self.home_xy[1])
        else:
            self._hold_hover(pose)


def main(args=None):
    rclpy.init(args=args)
    node = HolonomicMazeExplorer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
