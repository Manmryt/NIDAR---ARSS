# Autonomous 3D Mapping & Geometry-Based Survivor Detection Pipeline

End-to-end ROS 2 Humble + Gazebo Harmonic pipeline for autonomous exploration, stop-and-scan bottom-hemisphere 3D LiDAR sweeping, fused 3D voxel mapping, and geometry-based human survivor localization.

## 1. Stop-and-Scan System Loop
1. **Autonomous Exploration (`autonomous_explorer.py`):** Explores frontiers on `/cmd_vel` at `1.2 m` altitude while `slam_toolbox` builds `/map` (`0.05 m`) from `/scan_2d`.
2. **Junction Detection & Hold (`auto_scan_trigger.py`):** Detects junctions/rooms (3+ cardinal directions > `1.15 m`) and publishes `True` on `/hold_for_scan` so the drone halts in a steady hover.
3. **Bottom-Hemisphere 3D Sweep (`dual_mode_lidar_node`):** Triggered via `/trigger_3d_scan`, sweeps the LiDAR `+90°` to `-90°` to publish `/lidar_3d/cloud_complete` (~45k points) while gating `/scan_2d`, then returns to `0°` and releases `/hold_for_scan`.
4. **Voxel Fusion & Non-Wall Detection (`non_wall_detector_node.py`):** Fuses `/map_3d` (`0.05 m` voxels, clipped at `1.70 m`), logs scan zones (`/junction_markers`), and publishes persistent red survivor boxes (`/non_wall_markers`).

## 2. Survivor Detection Logic (`non_wall_detector_node.py`)
1. **TF2 Alignment:** Latest `map <- odom` lookup to avoid lag drops during 6-second sweeps.
2. **Dynamic Floor & Height Bandpass:** 2nd-percentile `floor_z`, keeping `[0.07 m, 0.98 m]` (covers lying ~`0.32 m` and sitting ~`0.85 m` humans).
3. **Drone Body Removal:** Drops points within `0.30 m` radius of `base_link`.
4. **Known Free Space + Roof-Safe Dual Wall Veto:** Keeps only known free `/map` cells (`0 <= grid < 50`), `>= 0.16 m` from 2D walls (EDT), and `>= 0.14 m` from same-scan 3D upper wall columns (`1.05–1.65 m`, rejecting drifted walls while staying below `net_roof`).
5. **Voxelization & DBSCAN:** `0.04 m` voxels clustered with `eps = 0.16 m`, `min_samples = 10`.
6. **Shape & PCA Flatness Filter:** Keeps clusters with `dz` in `[0.10, 0.95 m]`, longest XY in `[0.28, 2.00 m]`, shortest XY `>= 0.09 m`, and PCA flatness `(lambda2 - lambda3) / lambda1 < 0.45`.
7. **Persistent Merging:** Merges hits within `0.85 m` and republishes `/non_wall_markers` and `/junction_markers` at `1 Hz`.

## 3. Small Arena Validation (5/5 Passed)
| Test Object | Ground Truth `(x, y)` | Detector Output | Result |
| :--- | :--- | :--- | :--- |
| `survivor_wallhug` (17 cm from wall) | `(2.65, -4.12)` | `S1 (2.7, -4.1)` | Pass (~5 cm) |
| `survivor_center` (lying, West Room) | `(2.65, -5.50)` | `S2 (2.8, -5.5)` | Pass (~15 cm) |
| `survivor_junction` (lying, T-junction) | `(4.73, -4.35)` | `S3 (4.6, -4.4)` | Pass (~14 cm) |
| `survivor_sitting` (upright, East Room) | `(6.85, -5.45)` | `S4 (6.7, -5.4)` | Pass (vertical box) |
| `decoy_flat_panel` (`0.90x0.04x0.70 m`) | `(6.85, -4.25)` | Rejected (`sz` + `flat=0.56`) | Pass (0 false positives) |

## 4. Usage

    bash survivor_detection/start_small_demo.sh   # Small 2-room validation benchmark
    bash survivor_detection/start_live_demo.sh    # Full 6-survivor NIDAR maze
