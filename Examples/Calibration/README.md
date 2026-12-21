# ORB-SLAM3 相机标定与 RealSense 工具

本目录包含 USB 相机/RealSense 彩色相机的标定工具、棋盘格文件，以及 D405 彩深检查程序。

## 1. 棋盘格

已生成的文件：`checkerboard_10x7_25mm_A4.pdf`（矢量 PDF）和对应 SVG。

- A4 横向打印，选择“实际大小 / 100%”，不要勾选“适合页面”。
- 共 10×7 个方格，每格 25 mm，供标定脚本检测 9×6 个**内角点**。
- 打印后用尺确认格子边长，再把纸固定在平整硬板上。

重新生成 PDF 或 SVG：

```bash
cd /root/kuavo_ws/ORB_SLAM3
python3 Examples/Calibration/generate_checkerboard.py
python3 Examples/Calibration/generate_checkerboard.py --output /tmp/checkerboard.svg
```

默认 SVG/PDF 在 A4 横向页面居中。若页面尺寸或方格参数自定义后超出纸张，生成程序会报错。

## 2. 普通 USB 相机标定

`calibrate_usb.py` 默认适配先前的 `/dev/video0`、MJPG、1280×720 模式。标定参数必须与之后运行 SLAM 的设备、分辨率、焦距和对焦状态一致。

```bash
cd /root/kuavo_ws/ORB_SLAM3
python3 Examples/Calibration/calibrate_usb.py --help
python3 Examples/Calibration/calibrate_usb.py
```

传统有窗口模式：棋盘格被检测到时按 `s` 保存一帧；采够至少 20 张，按 `q` 计算。每张图片应包含完整棋盘格，覆盖画面中央、边缘，并改变距离和倾角。

若 GTK/X11 在容器中因 MIT-SHM 崩溃，可尝试无窗口自动采集：

```bash
python3 Examples/Calibration/calibrate_usb.py --headless
```

自动采集模式会周期性挑选棋盘格位置/大小有变化的帧；采满默认 30 张后计算，或积累至少 20 张后按 Ctrl+C。输出默认写入 `Examples/Monocular/USB_1280x720.yaml`；已有文件不会自动覆盖，确认要覆盖后才加 `--force`。

常用选项：

- `--device`：V4L2 设备编号或设备路径。
- `--width/--height/--fps`：需与之后运行模式完全相同。
- `--fourcc MJPG`：采集像素格式。
- `--cols/--rows`：棋盘格内角点列/行数，默认 9×6。
- `--min-samples/--max-samples`：采集张数；无窗口模式最多采满 `max-samples` 后自动结束。
- `--output`：相机 YAML 输出路径。

例如指定设备和输出：

```bash
python3 Examples/Calibration/calibrate_usb.py \
  --device /dev/video0 --width 1280 --height 720 --fps 30 --fourcc MJPG \
  --output Examples/Monocular/MyUSB_1280x720.yaml
```

## 3. RealSense 405 V4L2 单目彩色流

`calibrate_realsense405_color.py` 是**单目 V4L2 彩色流**的标定入口：设备为 RealSense 彩色视频节点，YUYV、640×480、30 fps。脚本复用 USB 标定流程，默认无窗口自动采集；输出是 `Examples/Monocular/RealSense405_Color_640x480.yaml`。

```bash
cd /root/kuavo_ws/ORB_SLAM3
python3 -u Examples/Calibration/calibrate_realsense405_color.py
```

把棋盘放在彩色镜头前，缓慢改变位置、距离和倾角。默认采满 30 个有差异的有效姿态后自动标定；至少 20 张后也可按 Ctrl+C 计算。此文件**不能自动当作 SDK RGB-D 彩色参数**：SDK 和 V4L2 路径的成像模式可能不同，实际运行流与标定图像必须匹配。

## 4. RealSense 405 SDK RGB-D 彩色内参标定

SDK RGB-D 程序使用 librealsense 的 BGR8 彩色流和 Z16 深度流，深度对齐到彩色流。SDK 工厂内参、V4L2 彩色标定、SDK 彩色棋盘格标定是不同来源，不能混为一套参数。

### 4.1 采集 SDK 彩色图像

先编译 CMake 目标（系统需安装 librealsense2）：

```bash
cd /root/kuavo_ws/ORB_SLAM3
export OpenCV_DIR="$HOME/.local/opencv-4.4.0/lib/cmake/opencv4"
export CMAKE_PREFIX_PATH="$HOME/.local/pangolin-0.6:/opt/ros/noetic:${CMAKE_PREFIX_PATH:-}"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target capture_realsense405_sdk -j2
```

如需自动筛选明显倾斜和画面边缘视角，可另编译 `capture_realsense405_sdk_auto`：

```bash
cmake --build build --target capture_realsense405_sdk_auto -j2
mkdir -p /tmp/d405-sdk-calibration-new
LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" NO_AT_BRIDGE=1 \
  ./Examples/Calibration/capture_realsense405_sdk_auto /tmp/d405-sdk-calibration-new
```

默认自动保存 30 张合格图，其中至少 12 张棋盘倾角不小于 15°，并且**左、右、上、下四边各至少有 4 张**角点进入画面外侧 15% 区域；这比只统计“任意一侧碰边”更能约束视场覆盖。
程序还会拒绝棋盘格过小或与上一张位置、面积和姿态都过于相似的图像。预览窗口显示倾角、四边配额和拒绝原因；所有配额达成后自动退出，按 `q` 可以提前终止。参数可用 `--help` 查看；可通过 `--target`、`--min-tilted`、`--min-edge`、`--tilt-deg` 和 `--edge-fraction` 调整要求。

请使用**新的空目录**，程序拒绝覆盖已有 `frame_N.png`。在没有图形桌面的容器中，可按上一节方式对采集命令设置 `LD_PRELOAD` 和 `NO_AT_BRIDGE=1`。

启动 SDK 彩色采集。因为该工具显示 OpenCV 窗口，在此仓库容器的 X11/MIT-SHM 环境下需预加载兼容库：

```bash
mkdir -p /tmp/d405-sdk-calibration
LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" NO_AT_BRIDGE=1 \
  ./Examples/Calibration/capture_realsense405_sdk /tmp/d405-sdk-calibration
```

使用 9×6 个内角点棋盘格。将棋盘在视野中心、四角/边缘、近远距离以及明显的左右/上下倾角下拍摄；按 `s` 保存检测成功的一帧，至少保存 20 张，最好 30–50 张，按 `q` 退出。避免 50 张几乎正对棋盘的重复图像；这些图像即使重投影 RMS 很小，也可能令焦距估计不稳定。

SDK 彩色/深度对齐和完整内参标定需要不同检查：棋盘格采集只标定彩色镜头的 OpenCV 针孔内参/畸变，并不会重新求彩深外参或深度尺度。

### 4.2 计算并查看结果

```bash
python3 Examples/Calibration/calibrate_realsense405_sdk.py /tmp/d405-sdk-calibration
```

对照自由焦距与固定 SDK 工厂焦距的候选（采用偶/奇编号图像划分训练和留出集）：

```bash
python3 Examples/Calibration/compare_realsense405_calibrations.py /tmp/d405-sdk-calibration-new
```

它不会修改当前 YAML；只输出候选 `RealSense405_SDK_factory_focal.yaml` 和误差报告。
若边缘 RMS 显示 N/A，表示留出图片未覆盖画面外侧 15%，还需补拍倾斜且移到边缘的图像。

默认输出 `Examples/RGB-D/RealSense405_SDK.yaml`。如果文件已经存在，脚本会拒绝覆盖；如需重新生成，请先备份并删除/另选输出路径，再重新运行。检查打印的 RMS 和生成 YAML：相机必须为 SDK BGR8 640×480，`Camera.RGB: 0`。内参应来自这次 SDK 彩色棋盘图，而不是直接复制 V4L2 YAML 或无核验地改成 SDK 工厂值。

## 5. D405 RGB-D 深度、尺度与彩深对齐检查

`test_realsense405_depth` 使用 librealsense 同时打开 BGR8 和 Z16，将深度对齐到彩色图，打印 SDK 彩色内参、畸变模型、深度单位、有效深度比例和中心区域多帧中位数。可传入已知的物距进行尺度核验，并保存用于目视检查的彩色、深度和轮廓叠加 PNG：

```bash
cmake --build build --target test_realsense405_depth -j2
./Examples/Calibration/test_realsense405_depth --help
./Examples/Calibration/test_realsense405_depth \
  --min-depth 0.06 --max-depth 0.30 \
  --reference-distance 0.20 --output-prefix /tmp/d405-check
```

`--reference-distance` 必须是你用尺实际量得的距离示例，以上 0.20 m 不能盲目照抄。检查 `/tmp/d405-check_color.png`、`_depth.png`、`_overlay.png`；洋红线是有效深度区域边界，黄色框是中心 40×40 px 距离统计区域。无效深度为 0，不参与中心中位数和范围计数。

建议使用多个已知距离的平整目标验证 SDK 米制深度；检查彩深叠加时，要区分物体边缘的视差空洞与全图持续错位。只有出现重复、可测的偏差后，才考虑标定深度尺度或彩深外参；不要用彩色内参改动来“补偿”彩深错位。

## 6. 工具与输出说明

- `disable_xshm.c`：由 CMake 构建为 `lib/libdisable_xshm.so`，供容器图形程序局部绕开 X11 MIT-SHM；标定 GUI 启动时通过 `LD_PRELOAD` 使用。
- `test_realsense405_depth.cc`：D405 同步彩深、对齐和距离诊断。
- `capture_realsense405_sdk.cc` / `calibrate_realsense405_sdk.py`：SDK BGR 彩色图片采集和内参计算。
- `generate_checkerboard.py`：不依赖 `svgfig` 的矢量棋盘格 PDF/SVG 生成器。
- 标定照片保存在 `/tmp` 的只是示例路径；实际可换为有足够空间的目录。不要把私密图像或未经确认的个人标定文件推送到公开仓库。
