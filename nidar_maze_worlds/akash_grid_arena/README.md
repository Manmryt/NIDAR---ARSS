# Akash's grid arena

A practice arena for the NIDAR AirMouse mission, in Gazebo.

## How to use it
    gz sim -r NIDAR_Arena_BY_AKash.sdf

You need Ubuntu 22.04 and Gazebo Harmonic.

## What is inside
- 6 rooms (2 m x 2 m), 1 m corridors, walls 2.44 m high
- 6 red cylinders (survivors) and 3 orange boxes (obstacles)
- a simple test drone with a 2D LiDAR, at the entry on the left
  (not the ArduPilot Iris)

## Change the layout
    python3 make_arena.py
Edit the MAP drawing inside make_arena.py first.
  # = solid   . = free   E = entry/exit   S = survivor   O = obstacle
