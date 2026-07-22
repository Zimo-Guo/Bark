#!/usr/bin/env bash
set -e

ROBOT="${1:-go2}"
SCENE="${2:-scene_terrain_highfriction.xml}"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

export LD_LIBRARY_PATH="/opt/unitree_robotics/lib:/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export DISPLAY=:1

cd "$SCRIPT_DIR"
exec ./simulate/build/unitree_mujoco -r "$ROBOT" -s "$SCENE"
