#!/usr/bin/env python3
"""
Indoor maze arena generator (Gazebo / gz sim SDF world).

Spec implemented
----------------
- Total arena <= 15 m x 15 m           (default outer size 14.75 m)
- Modular grid, uniform cell pitch     (cell = 1.0 m clear + 0.05 m wall)
- Every corridor 1.0 m clear width     (one grid cell wide)
- Standard room 2 m x 2 m clear        (2x2 cells, internal walls removed)
- Clear height >= 8 ft (2.44 m)        (walls 2.5 m, net roof at 2.5 m)
- Net roof over the whole arena        (thin semi-transparent collision plane)
- Entry and exit point                 (floor markers; same cell by default)
- Hidden layout                        (--seed gives a different maze each time)

Usage
-----
    python3 generate_arena.py --seed 7 --rooms 4
    python3 generate_arena.py --seed 7 --separate-exit      # exit on opposite side
"""
import argparse
import json
import random
from collections import deque

CLEAR = 1.0          # clear corridor width (m)
WALL_T = 0.05        # wall thickness (m)
PITCH = CLEAR + WALL_T
WALL_H = 2.5         # wall height (m)  >= 8 ft = 2.44 m
NET_Z = WALL_H       # net roof height
MAX_SIZE = 15.0


def build_maze(n, rooms, seed, separate_exit, loops=10):
    rng = random.Random(seed)
    # vwall[r][c]: vertical wall on line x=c spanning row r      (c in 0..n)
    # hwall[r][c]: horizontal wall on line y=r spanning column c (r in 0..n)
    vwall = [[True] * (n + 1) for _ in range(n)]
    hwall = [[True] * n for _ in range(n + 1)]

    dirs = ((1, 0), (-1, 0), (0, 1), (0, -1))

    def carve(c, r, dc, dr):
        if dc == 1:
            vwall[r][c + 1] = False
        elif dc == -1:
            vwall[r][c] = False
        elif dr == 1:
            hwall[r + 1][c] = False
        else:
            hwall[r][c] = False

    # Rooms are 2x2-cell blocks, never in the entry/exit rows and never touching
    # each other. Every room is a dead end with EXACTLY ONE doorway: the
    # corridors are carved around the rooms first, then each room is attached
    # to the corridor network through a single opening.
    for attempt in range(200):
        vwall = [[True] * (n + 1) for _ in range(n)]
        hwall = [[True] * n for _ in range(n + 1)]

        placed, tries = [], 0
        while len(placed) < rooms and tries < 5000:
            tries += 1
            c, r = rng.randrange(0, n - 1), rng.randrange(1, n - 2)
            if any(abs(c - pc) < 3 and abs(r - pr) < 3 for pc, pr in placed):
                continue
            placed.append((c, r))
        room_of = {}
        for i, (c, r) in enumerate(placed):
            for dc in (0, 1):
                for dr in (0, 1):
                    room_of[(c + dc, r + dr)] = i
            vwall[r][c + 1] = False          # open the inside of the room
            vwall[r + 1][c + 1] = False
            hwall[r + 1][c] = False
            hwall[r + 1][c + 1] = False

        # Perfect maze over the non-room cells only
        free = [(c, r) for r in range(n) for c in range(n) if (c, r) not in room_of]
        sc, sr = rng.choice(free)
        seen = {(sc, sr)}
        stack = [(sc, sr)]
        while stack:
            c, r = stack[-1]
            opts = []
            for dc, dr in dirs:
                nc, nr = c + dc, r + dr
                if 0 <= nc < n and 0 <= nr < n and (nc, nr) not in room_of and (nc, nr) not in seen:
                    opts.append((dc, dr))
            if not opts:
                stack.pop()
                continue
            dc, dr = rng.choice(opts)
            carve(c, r, dc, dr)
            seen.add((c + dc, r + dr))
            stack.append((c + dc, r + dr))
        if len(seen) != len(free):
            continue                          # rooms cut the corridors apart: retry

        # One doorway per room
        for i, (c, r) in enumerate(placed):
            edges = []
            for dc in (0, 1):
                for dr in (0, 1):
                    cc, rr = c + dc, r + dr
                    for ddc, ddr in dirs:
                        nc, nr = cc + ddc, rr + ddr
                        if 0 <= nc < n and 0 <= nr < n and (nc, nr) not in room_of:
                            edges.append((cc, rr, ddc, ddr))
            carve(*rng.choice(edges))
        break
    else:
        raise SystemExit("could not place rooms; try fewer --rooms")

    # --- Connecting corridors (loops) -------------------------------------
    # Knock out extra wall segments between corridor cells so there is more than
    # one route between places. Only a wall whose two sides are currently far
    # apart by path is opened (a real shortcut, not a tiny kink), never a room
    # wall, and never one that would create a wide open 2x2 area.
    lrng = random.Random(seed + 2000)
    MIN_LOOP_GAP = 6

    def put(c, r, dc, dr, val):
        if dc == 1:
            vwall[r][c + 1] = val
        elif dc == -1:
            vwall[r][c] = val
        elif dr == 1:
            hwall[r + 1][c] = val
        else:
            hwall[r][c] = val

    def open_2x2(c, r):
        if not (0 <= c < n - 1 and 0 <= r < n - 1):
            return False
        return not (vwall[r][c + 1] or vwall[r + 1][c + 1] or hwall[r + 1][c] or hwall[r + 1][c + 1])

    cands = []
    for r in range(n):
        for c in range(n):
            if (c, r) in room_of:
                continue
            for dc, dr in ((1, 0), (0, 1)):
                nc, nr = c + dc, r + dr
                if nc < n and nr < n and (nc, nr) not in room_of:
                    wall = vwall[r][c + 1] if dc == 1 else hwall[r + 1][c]
                    if wall:
                        cands.append((c, r, dc, dr))
    lrng.shuffle(cands)
    added = 0
    for c, r, dc, dr in cands:
        if added >= loops:
            break
        if bfs(vwall, hwall, n, (c, r)).get((c + dc, r + dr), 999) < MIN_LOOP_GAP:
            continue
        put(c, r, dc, dr, False)
        blocks = ((c, r), (c, r - 1)) if dc == 1 else ((c, r), (c - 1, r))
        if any(open_2x2(*b) for b in blocks):
            put(c, r, dc, dr, True)      # would make a wide open area: undo
            continue
        added += 1

    # Entry on south boundary
    entry_c = rng.randrange(n)
    hwall[0][entry_c] = False
    entry = (entry_c, 0)

    if separate_exit:
        dist = bfs(vwall, hwall, n, entry)
        cands = [(c, n - 1) for c in range(n)]
        exit_c = max(cands, key=lambda p: dist.get(p, -1))[0]
        hwall[n][exit_c] = False
        exit_ = (exit_c, n - 1)
    else:
        exit_ = entry
    return vwall, hwall, placed, entry, exit_


def neighbors(vwall, hwall, n, c, r):
    if c + 1 < n and not vwall[r][c + 1]:
        yield c + 1, r
    if c - 1 >= 0 and not vwall[r][c]:
        yield c - 1, r
    if r + 1 < n and not hwall[r + 1][c]:
        yield c, r + 1
    if r - 1 >= 0 and not hwall[r][c]:
        yield c, r - 1


def bfs(vwall, hwall, n, start):
    dist = {start: 0}
    q = deque([start])
    while q:
        c, r = q.popleft()
        for nb in neighbors(vwall, hwall, n, c, r):
            if nb not in dist:
                dist[nb] = dist[(c, r)] + 1
                q.append(nb)
    return dist


def merge_segments(flags):
    """flags: list of bools -> list of (start, end) index runs where True."""
    runs, start = [], None
    for i, f in enumerate(flags + [False]):
        if f and start is None:
            start = i
        elif not f and start is not None:
            runs.append((start, i))
            start = None
    return runs


def wall_boxes(vwall, hwall, n):
    off = n * PITCH / 2.0
    boxes = []  # (cx, cy, sx, sy)
    for r in range(n + 1):  # horizontal lines
        for a, b in merge_segments(hwall[r]):
            x0, x1 = a * PITCH - off - WALL_T / 2, b * PITCH - off + WALL_T / 2
            boxes.append(((x0 + x1) / 2, r * PITCH - off, x1 - x0, WALL_T))
    for c in range(n + 1):  # vertical lines
        col = [vwall[r][c] for r in range(n)]
        for a, b in merge_segments(col):
            y0, y1 = a * PITCH - off - WALL_T / 2, b * PITCH - off + WALL_T / 2
            boxes.append((c * PITCH - off, (y0 + y1) / 2, WALL_T, y1 - y0))
    return boxes


def cell_center(c, r, n):
    off = n * PITCH / 2.0
    return (c + 0.5) * PITCH - off, (r + 0.5) * PITCH - off


def room_doors(vwall, hwall, c, r):
    """Number of 1 m doorways on the perimeter of the room whose bottom-left cell is (c, r)."""
    sides = [vwall[r][c], vwall[r + 1][c], vwall[r][c + 2], vwall[r + 1][c + 2],
             hwall[r][c], hwall[r][c + 1], hwall[r + 2][c], hwall[r + 2][c + 1]]
    return sum(1 for s in sides if not s)


def place_survivors(n, count, rooms, entry, vwall, hwall, seed):
    """Pick `count` distinct cells for survivors. Uses its own RNG so the maze
    itself never changes. Prefers rooms, then dead ends, keeps them spread out
    and away from the entry. Returns list of dicts (id, cell, x, y, yaw)."""
    rng = random.Random(seed + 1000)
    dist = bfs(vwall, hwall, n, entry)
    room_cells = []
    for c, r in rooms:
        room_cells.append([(c + dc, r + dr) for dc in (0, 1) for dr in (0, 1)])
    dead_ends = [p for p in dist if len(list(neighbors(vwall, hwall, n, *p))) == 1]
    others = [p for p in dist]
    rng.shuffle(dead_ends)
    rng.shuffle(others)

    candidates = []
    rcs = room_cells[:]
    rng.shuffle(rcs)
    for cells in rcs:
        candidates.append(rng.choice(cells))
    candidates += dead_ends + others

    chosen = []
    for min_gap in (3, 2, 1, 0):
        for p in candidates:
            if len(chosen) >= count:
                break
            if p in chosen or dist[p] < 3:
                continue
            if all(max(abs(p[0] - q[0]), abs(p[1] - q[1])) >= min_gap for q in chosen):
                chosen.append(p)
        if len(chosen) >= count:
            break

    out = []
    for i, (c, r) in enumerate(chosen[:count], start=1):
        cx, cy = cell_center(c, r, n)
        out.append({"id": i, "cell": [c, r],
                    "x": round(cx + rng.uniform(-0.15, 0.15), 3),
                    "y": round(cy + rng.uniform(-0.15, 0.15), 3),
                    "yaw": round(rng.uniform(0, 3.14159), 3),
                    "in_room": any((c, r) in cells for cells in room_cells)})
    return out


def survivor_xml(s):
    """A person lying on the floor, built from simple shapes (orange top, blue legs)."""
    def vis(name, geom, pose, color):
        return (f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>'
                f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>')
    cyl = lambda r, l: f"<cylinder><radius>{r}</radius><length>{l}</length></cylinder>"
    sph = lambda r: f"<sphere><radius>{r}</radius></sphere>"
    box = lambda x, y, z: f"<box><size>{x} {y} {z}</size></box>"
    along = "0 1.5708 0"  # rotate cylinders to lie along x
    parts = [
        vis("torso", cyl(0.16, 0.6), f"0 0 0.16 {along}", "0.95 0.45 0.05"),
        vis("legs", cyl(0.09, 0.8), f"0.75 0 0.09 {along}", "0.1 0.2 0.7"),
        vis("head", sph(0.11), "-0.42 0 0.16 0 0 0", "0.9 0.7 0.55"),
        vis("arm_l", box(0.5, 0.07, 0.07), "-0.05 0.22 0.08 0 0 0", "0.95 0.45 0.05"),
        vis("arm_r", box(0.5, 0.07, 0.07), "-0.05 -0.22 0.08 0 0 0", "0.95 0.45 0.05"),
    ]
    col = (f'<collision name="body_col"><pose>0.15 0 0.16 0 0 0</pose><geometry>'
           f'{box(1.5, 0.5, 0.32)}</geometry></collision>')
    return (f'\n    <model name="survivor_{s["id"]}"><static>true</static>'
            f'<pose>{s["x"]} {s["y"]} 0 0 0 {s["yaw"]}</pose>'
            f'<link name="body">{col}{"".join(parts)}</link></model>\n')


def box_xml(name, pose, size, ambient, diffuse, alpha=1.0, collision=True):
    sx, sy, sz = size
    col = f"""
        <collision name="{name}_col"><pose>{pose}</pose>
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>""" if collision else ""
    return f"""{col}
        <visual name="{name}_vis"><pose>{pose}</pose>
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{ambient} {alpha}</ambient><diffuse>{diffuse} {alpha}</diffuse></material>
          <transparency>{1 - alpha:.2f}</transparency></visual>"""


def write_sdf(path, n, boxes, entry, exit_, separate_exit, survivors=(), rooms=()):
    off = n * PITCH / 2.0
    survivor_models = "".join(survivor_xml(s) for s in survivors)
    size = n * PITCH + WALL_T
    walls = "".join(
        box_xml(f"wall_{i}", f"{cx:.4f} {cy:.4f} {WALL_H / 2:.4f} 0 0 0",
                (sx, sy, WALL_H), "0.75 0.72 0.65", "0.75 0.72 0.65")
        for i, (cx, cy, sx, sy) in enumerate(boxes))

    net = box_xml("net", f"0 0 {NET_Z + 0.005:.4f} 0 0 0", (size, size, 0.01),
                  "0.2 0.2 0.2", "0.3 0.3 0.3", alpha=0.25)

    ex, ey = cell_center(*entry, n)
    xx, xy = cell_center(*exit_, n)
    if separate_exit:
        marks = (box_xml("entry_mark", f"{ex:.3f} {ey:.3f} 0.006 0 0 0", (0.8, 0.8, 0.01),
                         "0 0.8 0", "0 0.8 0", collision=False) +
                 box_xml("exit_mark", f"{xx:.3f} {xy:.3f} 0.006 0 0 0", (0.8, 0.8, 0.01),
                         "0.9 0 0", "0.9 0 0", collision=False))
    else:
        marks = box_xml("entry_exit_mark", f"{ex:.3f} {ey:.3f} 0.006 0 0 0", (0.8, 0.8, 0.01),
                        "0 0.6 0.9", "0 0.6 0.9", collision=False)

    room_floor = "".join(
        box_xml(f"room_floor_{i}", f"{(c + 1) * PITCH - off:.4f} {(r + 1) * PITCH - off:.4f} 0.003 0 0 0",
                (2 * PITCH - WALL_T, 2 * PITCH - WALL_T, 0.006), "0.45 0.65 0.95", "0.45 0.65 0.95",
                collision=False)
        for i, (c, r) in enumerate(rooms, start=1))
    marks = marks + room_floor

    spawn_y = -off - 0.9
    sdf = f"""<?xml version="1.0" ?>
<!-- Auto-generated by generate_arena.py : indoor maze arena {size:.2f} m x {size:.2f} m -->
<!-- Entry cell {entry}, exit cell {exit_}. Suggested drone spawn: {ex:.2f} {spawn_y:.2f} 0.2 -->
<sdf version="1.9">
  <world name="maze_arena">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.8066</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.75 0.8 1</background><shadows>true</shadows></scene>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <latitude_deg>23.8315</latitude_deg><longitude_deg>91.2868</longitude_deg>
      <elevation>20</elevation><heading_deg>0</heading_deg>
    </spherical_coordinates>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane"><static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="vis"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual>
      </link>
    </model>

    <model name="maze_walls"><static>true</static>
      <link name="walls">{walls}
      </link>
    </model>

    <model name="net_roof"><static>true</static>
      <link name="net">{net}
      </link>
    </model>

    <model name="markers"><static>true</static>
      <link name="floor_marks">{marks}
      </link>
    </model>
{survivor_models}  </world>
</sdf>
"""
    with open(path, "w") as f:
        f.write(sdf)


def ascii_map(vwall, hwall, n, entry, exit_):
    lines = []
    for r in range(n, -1, -1):
        lines.append("".join("+" + ("---" if hwall[r][c] else "   ") for c in range(n)) + "+")
        if r > 0:
            rr = r - 1
            row = ""
            for c in range(n + 1):
                row += "|" if vwall[rr][c] else " "
                if c < n:
                    mark = "E" if (c, rr) == entry and entry == exit_ else \
                           "S" if (c, rr) == entry else "X" if (c, rr) == exit_ else " "
                    row += f" {mark} "
            lines.append(row)
    return "\n".join(lines)


def preview(path, boxes, n, entry, exit_, rooms, survivors=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    off = n * PITCH / 2.0
    fig, ax = plt.subplots(figsize=(7, 7))
    for cx, cy, sx, sy in boxes:
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color="#333"))
    for i, (c, r) in enumerate(rooms, start=1):
        ax.add_patch(Rectangle((c * PITCH - off + WALL_T / 2, r * PITCH - off + WALL_T / 2),
                               2 * PITCH - WALL_T, 2 * PITCH - WALL_T, color="#cfe8ff", zorder=0))
        ax.text((c + 1) * PITCH - off, (r + 1) * PITCH - off - 0.55, f"ROOM {i}\n2x2 m",
                ha="center", va="center", fontsize=6, color="#1c5fa8", zorder=2)
    for (c, r), col, lab in ((entry, "green", "ENTRY"), (exit_, "red", "EXIT")):
        x, y = cell_center(c, r, n)
        ax.add_patch(Rectangle((x - .4, y - .4), .8, .8, color=col, alpha=.5, zorder=1))
        if entry != exit_ or lab == "ENTRY":
            ax.text(x, y, lab if entry != exit_ else "ENTRY/EXIT", ha="center", va="center", fontsize=7)
    for s in survivors:
        ax.plot(s["x"], s["y"], marker="o", color="#e8590c", markersize=9, zorder=3)
        ax.text(s["x"], s["y"], str(s["id"]), color="white", ha="center", va="center",
                fontsize=6, zorder=4, fontweight="bold")
    ax.set_xlim(-off - 0.5, off + 0.5)
    ax.set_ylim(-off - 0.5, off + 0.5)
    ax.set_aspect("equal")
    ax.set_title(f"Maze arena {n * PITCH + WALL_T:.2f} m x {n * PITCH + WALL_T:.2f} m "
                 f"(light blue = 2x2 m rooms)")
    fig.savefig(path, dpi=130, bbox_inches="tight")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--cells", type=int, default=14, help="grid cells per side (14 -> 14.75 m)")
    ap.add_argument("--rooms", type=int, default=4, help="number of 2x2 m rooms")
    ap.add_argument("--separate-exit", action="store_true",
                    help="exit on the far (north) wall instead of the same opening as the entry")
    ap.add_argument("--loops", type=int, default=10,
                    help="extra connecting corridors (loops) in the maze; 0 = one route only")
    ap.add_argument("--survivors", type=int, default=6, help="number of survivors (0-6)")
    ap.add_argument("--out", default="maze_arena")
    a = ap.parse_args()

    size = a.cells * PITCH + WALL_T
    if size > MAX_SIZE:
        raise SystemExit(f"{size:.2f} m exceeds the {MAX_SIZE} m limit; use --cells <= 14")

    n = a.cells
    vwall, hwall, rooms, entry, exit_ = build_maze(n, a.rooms, a.seed, a.separate_exit, a.loops)
    boxes = wall_boxes(vwall, hwall, n)

    dist = bfs(vwall, hwall, n, entry)
    assert len(dist) == n * n, "maze has unreachable cells"
    assert exit_ in dist, "exit unreachable"

    if not 0 <= a.survivors <= 6:
        raise SystemExit("--survivors must be between 0 and 6")
    survivors = place_survivors(n, a.survivors, rooms, entry, vwall, hwall, a.seed)
    write_sdf(f"{a.out}.sdf", n, boxes, entry, exit_, a.separate_exit, survivors, rooms)
    layout = {"seed": a.seed, "cells": n, "pitch_m": PITCH, "clear_width_m": CLEAR,
              "wall_height_m": WALL_H, "outer_size_m": round(size, 3),
              "rooms": [{"id": i, "bottom_left_cell": [c, r],
                         "center_xy_m": [round((c + 1) * PITCH - n * PITCH / 2, 3),
                                         round((r + 1) * PITCH - n * PITCH / 2, 3)],
                         "clear_size_m": round(2 * PITCH - WALL_T, 3),
                         "doorways": room_doors(vwall, hwall, c, r)}
                        for i, (c, r) in enumerate(rooms, start=1)],
              "rooms_topleft_cell": rooms, "entry_cell": entry, "exit_cell": exit_,
              "shortest_path_cells": dist[exit_],
              "extra_connections": sum(len(list(neighbors(vwall, hwall, n, c, r)))
                                       for r in range(n) for c in range(n)) // 2
                                   - (n * n - 1) - len(rooms),
              "survivors": survivors}
    with open(f"{a.out}_layout.json", "w") as f:
        json.dump(layout, f, indent=2)
    with open(f"{a.out}_ascii.txt", "w") as f:
        f.write(ascii_map(vwall, hwall, n, entry, exit_) + "\n")
    preview(f"{a.out}_preview.png", boxes, n, entry, exit_, rooms, survivors)
    print(json.dumps(layout, indent=2))
    print(f"wall boxes: {len(boxes)}  ->  {a.out}.sdf")


if __name__ == "__main__":
    main()
