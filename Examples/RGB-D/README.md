# RGB-D 示例与 RealSense D405 稠密点云

本目录包含 ORB-SLAM3 的 RGB-D 数据集示例，以及面向 **Intel RealSense D405** 的 SDK RGB-D 实时示例。

> D405 入口使用 librealsense 同步获取 BGR 彩色图和 Z16 深度图，将深度对齐到彩色图并换算成米。必须使用 SDK 彩色流对应的标定文件；不能直接把 V4L2 单目配置 `Examples/Monocular/RealSense405_Color_640x480.yaml` 用于 RGB-D。

## 编译 D405 工具

系统需要已经安装 librealsense2、OpenCV 4.4、Pangolin 和 PCL common/filters。仓库的 CMake 会在找到 librealsense2 时启用相应目标：

```bash
cd /root/kuavo_ws/ORB_SLAM3
export OpenCV_DIR="$HOME/.local/opencv-4.4.0/lib/cmake/opencv4"
export CMAKE_PREFIX_PATH="$HOME/.local/pangolin-0.6:/opt/ros/noetic:${CMAKE_PREFIX_PATH:-}"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rgbd_realsense405 capture_realsense405_sdk test_realsense405_depth -j2
```

## 标定 SDK 彩色流

### 1. 棋盘格

可打印 `Examples/Calibration/checkerboard_10x7_25mm_A4.pdf`：A4 横向、10×7 个方格、25 mm/格，对应 **9×6 个内角点**。打印选择“实际大小 / 100%”，不要缩放；打印后测量格子边长并将棋盘固定在平整板上。

### 2. 采集图片

采集程序通过 SDK 获取实际用于建图的 640×480 BGR 彩色流。容器的 X11 环境需预加载仓库的 MIT-SHM 兼容库：

```bash
cd /root/kuavo_ws/ORB_SLAM3
mkdir -p /tmp/d405-sdk-calibration
LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" NO_AT_BRIDGE=1 \
  ./Examples/Calibration/capture_realsense405_sdk /tmp/d405-sdk-calibration
```

棋盘格检测成功时按 `s` 保存；在画面中心、四角和边缘，以及不同距离和明显倾角下采集 30–50 张；按 `q` 结束。避免所有图片都正对棋盘或只在画面中心。相机一次只能被一个程序打开。

### 3. 计算参数

```bash
python3 Examples/Calibration/calibrate_realsense405_sdk.py /tmp/d405-sdk-calibration
```

脚本默认生成 `RealSense405_SDK.yaml`。如果目标文件已存在，请先备份并移走旧文件，或使用 `--output` 指定新路径。检查重投影 RMS；低 RMS 并不自动证明焦距准确，采集姿态必须有足够的角度和位置变化。此脚本求的是 SDK 彩色流内参与 OpenCV 针孔畸变参数，**不会重新标定深度尺度或彩深外参**。

D405 SDK 报告的彩色镜头畸变模型为 Inverse Brown Conrady，而此脚本输出 OpenCV Brown 参数。若两者焦距差异明显，程序会警告；不要只为了消除警告而直接替换参数。应检查彩深边缘是否重合，并用保留的未参与拟合图片验证重投影。

### 当前配置和焦距候选（请区分）

- `RealSense405_SDK.yaml`：原自由焦距配置，仍保留。
- `RealSense405_SDK.yaml.backup`：原配置备份。
- `RealSense405_SDK_factory_focal.yaml`：固定 SDK 工厂焦距 `fx/fy`，重新拟合其它参数生成的候选。
- `RealSense405_calibration_comparison.txt`：训练/留出 RMS 及边缘残差报告。

在当前 28 张自动筛选图片、奇数编号留出集上：旧活动 YAML RMS/边缘 RMS 为 `0.5443/1.0267 px`，固定工厂焦距候选为 `0.4945/0.7719 px`。两项都较低，因此 `run_realsense405_rgbd.sh` **默认实际加载候选 YAML** `RealSense405_SDK_factory_focal.yaml`；原 YAML 和 `.backup` 均未覆盖。这是二维标定误差胜出；候选仍需通过实测 RGB-D 平面和颜色/深度轮廓检查后，才可视为最终选定参数。

如比较结果需复算，脚本会同时将指定的当前配置加入相同留出集：

```bash
python3 Examples/Calibration/compare_realsense405_calibrations.py \
  /tmp/d405-sdk-calibration-new \
  --baseline Examples/RGB-D/RealSense405_SDK.yaml.backup \
  --force-candidate --force-report
```

## 测试对齐和深度尺度

程序默认将深度单位转换成米，使用 `RGBD.DepthMapFactor: 1.0`。诊断工具可显示有效深度覆盖率、中心 ROI 的多帧中位数及已知距离误差，并保存彩色、深度和边界叠加图：

```bash
./Examples/Calibration/test_realsense405_depth --help
./Examples/Calibration/test_realsense405_depth \
  --min-depth 0.06 --max-depth 0.30 \
  --reference-distance 0.20 --output-prefix /tmp/d405-check
```

`--reference-distance` 必须填写你实际测量的距离；`0.20` 仅为示例。将平整目标放在中心黄色 ROI，多个已知距离重复测量。查看 `/tmp/d405-check_color.png`、`_depth.png`、`_overlay.png`；叠加图中的洋红线表示**有效深度区域边界**，可与彩色物体边缘比较。深度遮挡边缘出现空洞不等于全局外参偏差。

## 运行实时 RGB-D SLAM

```bash
cd /root/kuavo_ws/ORB_SLAM3
bash Examples/RGB-D/run_realsense405_rgbd.sh \
  --min-depth 0.01 --max-depth 1.0
```

默认实际加载 `Examples/RGB-D/RealSense405_SDK_factory_focal.yaml`；启动器也可用 `--settings PATH` 指定其它完整 YAML。候选不存在时先运行上述比较脚本生成。过滤距离参数单位为米：深度为 0、非有限值、低于 `--min-depth` 或高于 `--max-depth` 的像素将被丢弃。根据实际目标距离及诊断得到的深度覆盖选择阈值，不要照抄示例值。

要显式回退到原自由焦距标定：

```bash
bash Examples/RGB-D/run_realsense405_rgbd.sh \
  --settings Examples/RGB-D/RealSense405_SDK.yaml \
  --min-depth 0.01 --max-depth 1.0
```

默认 Viewer 中：

- **Show Points**：ORB-SLAM3 实时更新的稀疏地图点。
- **Show Depth Cloud**：最近一帧成功跟踪画面的距离过滤点云快照，每隔 4 像素采样；它本身不是累计稠密地图。

实时深度默认通过 SDK 的 spatial、temporal 和 hole-filling 滤波器，再重新应用距离门限。滤波器跨帧保留状态；如需消融比较可用 `--no-depth-filters`。滤波会占用 CPU，可通过 `--depth-filter-every N` 降低滤波更新频率（未滤波帧仍照常跟踪）。

若容器不能显示图形窗口，添加 `--no-viewer`；此时不会显示这两种点云。

## 保存累计彩色稠密点云

`--save-pcd` 会累计**跟踪成功帧**的有效彩色深度点，将点投影到 SLAM 世界坐标并用体素融合，按 `rgb` 保存为 PCL 可读二进制 PCD：

```bash
bash Examples/RGB-D/run_realsense405_rgbd.sh \
  --min-depth 0.01 --max-depth 1.0 \
  --save-pcd RealSense405_RGBD_DenseMap.pcd
```

按 Ctrl+C 结束后保存。默认每 5 帧融合一次，每帧以 2 像素间隔采样，体素边长 5 mm，最多保存 100 万体素。可通过 `--integrate-every N` 和 `--voxel-size 米` 调整。地图重置时程序会清空此前融合结果，避免混合不同 SLAM 坐标系。没有成功跟踪的有效点时不会写入空 PCD。

每次融合时会先以 `--cloud-stride` 像素间隔采样（默认 4），再对该帧候选点运行 PCL `StatisticalOutlierRemoval`（默认 `--outlier-mean-k 8 --outlier-stddev 1.0`），最后才做体素累计。离群过滤针对每帧约几千个抽样点，而不是整张百万级累计地图，以控制运行时间。优先追求速度时可将间隔提高到 6/8、减少频率到 `--integrate-every 10`，或使用 `--no-outlier-filter`；这些做法会分别降低空间细节、融合密度或离群点抑制。

使用 PCL Viewer 查看：

```bash
cd /root/kuavo_ws/ORB_SLAM3
LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" \
  pcl_viewer RealSense405_RGBD_DenseMap.pcd
```

当前实测有过长时间 `tracking state 1/4` 且体素数为 0 的情况；这代表场景尚未完成跟踪初始化，不会得到有效地图。先改善深度覆盖、纹理、照明和相机运动，再判断建图输出。稠密图质量依赖 RGB-D 对齐、相机内参与深度数据质量。

## 其他 RGB-D 示例

- `rgbd_tum`：TUM RGB-D 数据集回放；参数和关联文件见 `rgbd_tum.cc`、`associations/`。
- `rgbd_realsense_D435i`：仓库自带 D435i 示例，不应直接当作 D405 配置使用。

有关棋盘格生成、单目 USB 标定、SDK 彩色采集程序的更多说明见 `Examples/Calibration/README.md`；D405 专项说明见本目录 `RealSense405_README.md`。
