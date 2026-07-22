#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

case "$(uname -m)" in
    aarch64|arm64) ONNX_PLATFORM="linux-aarch64" ;;
    *)             ONNX_PLATFORM="linux-x64" ;;
esac
ONNX_LIB="$SCRIPT_DIR/../../thirdparty/onnxruntime-${ONNX_PLATFORM}-1.22.0/lib"

export LD_LIBRARY_PATH="/opt/unitree_robotics/lib:$ONNX_LIB:/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

cd "$SCRIPT_DIR"
for arg in "$@"; do
    if [ "$arg" = "--auto-circle" ] && [ -x ./build_auto/go2_circle_ctrl ]; then
        exec ./build_auto/go2_circle_ctrl "$@"
    fi
done
if [ -x ./build_auto/go2_ctrl ]; then
    exec ./build_auto/go2_ctrl "$@"
fi
exec ./build/go2_ctrl "$@"
