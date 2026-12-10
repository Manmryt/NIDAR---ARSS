#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
python3 "$ROOT/arena/make_slam_arena.py"
gz sim -r "$ROOT/arena/slam_arena.sdf"
