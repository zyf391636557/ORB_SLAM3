# RealSense D405 RGB-D 实时点云

该程序与 `mono_realsense405_color` 独立：SDK 同时采集 640×480 BGR 图像和
Z16 深度、将深度对齐到彩色图，转换为米，过滤无效/超距值，再运行 RGB-D SLAM。

**首先标定 SDK 彩色流**：SDK 和原先 V4L2 彩色流的内参并不相同，
不要把 `Examples/Monocular/RealSense405_Color_640x480.yaml` 直接用于 RGB-D。

1. 用 `Examples/Calibration/checkerboard_10x7_25mm_A4.pdf` 打印棋盘格。
   安装/编译完成后，从项目根目录运行：

   ```sh
   mkdir -p /tmp/d405-sdk-calibration
   LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" NO_AT_BRIDGE=1 \
     ./Examples/Calibration/capture_realsense405_sdk /tmp/d405-sdk-calibration
   ```

   在角点检测成功时按 `s` 拍摄 20–40 张不同距离、角度、画面位置的棋盘格图片，
   按 `q` 结束。与建图程序不能同时占用相机。

2. 计算专用相机参数：

   ```sh
   python3 Examples/Calibration/calibrate_realsense405_sdk.py /tmp/d405-sdk-calibration
   ```

   这会生成 `Examples/RGB-D/RealSense405_SDK.yaml`。请检查重投影 RMS。
   如果启动时提示 YAML 内参与 SDK 工厂内参不同，程序会打印警告但继续运行；
   当前设备的实测棋盘格 RMS 约为 0.20 px，但焦距与 SDK 报告值相差约 12%。
   程序用 YAML 参数进行 SLAM 和深度点反投影；SDK 的彩深对齐仍使用设备标定，
   因此实际场景仍需检查彩深边界是否重合。不要仅为消除警告修改 YAML 焦距。

3. 运行：

   ```sh
   bash Examples/RGB-D/run_realsense405_rgbd.sh --min-depth 0.10 --max-depth 1.0 \
       --save-pcd RealSense405_RGBD_DenseMap.pcd
   ```

   传入的深度参数单位是米；值为零、NaN、低于最小距离和高于最大距离的像素
   均会从跟踪输入和点云中清零。可根据目标距离调节 `--max-depth`。
   Viewer 的 `Show Points` 是不断更新的稀疏 SLAM 地图点，
   `Show Depth Cloud` 是当前**跟踪成功帧**经过距离过滤、每 4 像素采样的
   彩色深度点云快照（不是逐帧融合的稠密地图）。两个开关可以单独控制。

   `--save-pcd` 为可选参数，按 Ctrl+C 时将**成功跟踪帧的过滤后深度**
   反投影至世界坐标，保存融合后的 XYZRGB 二进制 PCD；不再导出稀疏点。
   默认每 5 帧以 2 像素步长采样一次深度，用 5 mm 体素平均位置与颜色，
   最多 100 万个体素；可通过 `--voxel-size 0.005` 和 `--integrate-every 5`
   修改。地图重置或切换时，丢弃旧地图体素，避免混合不同坐标系。
   没有跟踪成功的有效深度点时不会生成空文件。
   如果图形环境不可用，添加 `--no-viewer`（不显示两种点云）。

4. 用 PCL 打开导出的文件：

   ```sh
   LD_PRELOAD="$PWD/lib/libdisable_xshm.so${LD_PRELOAD:+:$LD_PRELOAD}" \
       pcl_viewer RealSense405_RGBD_DenseMap.pcd
   ```

深度诊断可用 `./Examples/Calibration/test_realsense405_depth`；当前环境的样例帧
有效深度比例很低，建议将相机对准处于有效测距范围内的物体后复测。首次建图
需要有纹理的场景和合理的相机运动。新的 RGB-D 启动脚本使用二进制词袋
`Vocabulary/ORBvoc.bin`，也支持相机无显示运行。
如果连续输出 `tracking state 4`（LOST）且每帧仅数百或千余个过滤后的有效深度，
应优先改善深度质量和环境纹理，再按目标实际距离调整 `--min-depth`、`--max-depth`；
程序能够运行不等于已经建出可用地图。