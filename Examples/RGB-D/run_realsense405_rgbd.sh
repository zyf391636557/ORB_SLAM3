#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
settings="$root/Examples/RGB-D/RealSense405_SDK.yaml"
vocab="$root/Vocabulary/ORBvoc.bin"
binary="$root/Examples/RGB-D/rgbd_realsense405"
shim="$root/lib/libdisable_xshm.so"
for file in "$settings" "$vocab" "$binary" "$shim"; do
    if [[ ! -f "$file" ]]; then
        echo "缺少 $file；先标定 SDK 彩色流并编译 rgbd_realsense405。" >&2
        exit 1
    fi
done
export LD_LIBRARY_PATH="$HOME/.local/opencv-4.4.0/lib:$HOME/.local/pangolin-0.6/lib:/opt/ros/noetic/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export LD_PRELOAD="$shim${LD_PRELOAD:+:$LD_PRELOAD}"
export NO_AT_BRIDGE=1
cd "$root"
exec "$binary" "$vocab" "$settings" "$@"