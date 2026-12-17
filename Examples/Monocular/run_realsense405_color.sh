#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
settings="$project_dir/Examples/Monocular/RealSense405_Color_640x480.yaml"
binary="$project_dir/Examples/Monocular/mono_realsense405_color"
vocabulary="$project_dir/Vocabulary/ORBvoc.bin"

if [[ ! -f "$settings" ]]; then
    echo "缺少 RealSense 彩色相机标定文件：$settings" >&2
    echo "请先运行：python3 $project_dir/Examples/Calibration/calibrate_realsense405_color.py" >&2
    exit 1
fi
if [[ ! -x "$binary" ]]; then
    echo "缺少可执行文件：$binary" >&2
    echo "请先运行：cmake --build $project_dir/build --target mono_realsense405_color -j2" >&2
    exit 1
fi
if [[ ! -f "$vocabulary" ]]; then
    echo "缺少二进制词袋：$vocabulary" >&2
    echo "请先运行：python3 $project_dir/Vocabulary/convert_vocabulary.py $project_dir/Vocabulary/ORBvoc.txt $vocabulary" >&2
    exit 1
fi
shim="$project_dir/lib/libdisable_xshm.so"
if [[ ! -f "$shim" ]]; then
    echo "缺少容器 X11 兼容库：$shim" >&2
    echo "请先运行：cmake --build $project_dir/build --target disable_xshm -j2" >&2
    exit 1
fi

export LD_LIBRARY_PATH="$HOME/.local/opencv-4.4.0/lib:$HOME/.local/pangolin-0.6/lib:${LD_LIBRARY_PATH:-}"
export LD_PRELOAD="$shim${LD_PRELOAD:+:$LD_PRELOAD}"
export NO_AT_BRIDGE=1
cd "$project_dir"
exec "$binary" "$vocabulary" "$settings" "$@"