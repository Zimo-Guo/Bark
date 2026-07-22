#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# Auto-detect IP on 192.168.123.x subnet
AUTO_IP=$(ip -4 -o addr show | grep -oP '192\.168\.123\.\d+' | head -1)
if [ -z "$AUTO_IP" ]; then
    echo "ERROR: No 192.168.123.x address found" >&2
    exit 1
fi

# Generate runtime CycloneDDS config
RUNTIME_CFG="/tmp/go2_cyclonedds_$$.xml"
sed "s/__AUTO_IP__/$AUTO_IP/" "$SCRIPT_DIR/config/cyclonedds.xml" > "$RUNTIME_CFG"
trap "rm -f $RUNTIME_CFG" EXIT

echo "DDS binding to $AUTO_IP"

export LD_LIBRARY_PATH="/opt/unitree_robotics/lib:/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export CYCLONEDDS_URI="file://$RUNTIME_CFG"

cd "$SCRIPT_DIR"
exec ./build/go2_ctrl "$@"
