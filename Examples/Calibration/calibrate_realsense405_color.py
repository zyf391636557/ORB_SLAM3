#!/usr/bin/env python3
"""标定 RealSense 405 彩色相机（V4L2 YUYV 640x480@30，非深度或红外）。"""

from pathlib import Path

from calibrate_usb import main


# 使用 by-id 而非 /dev/video4，避免其他相机插拔后设备编号变化。
COLOR_DEVICE = (
    "/dev/v4l/by-id/usb-Intel_R__RealSense_TM__Depth_Camera_405_"
    "Intel_R__RealSense_TM__Depth_Camera_405-video-index4"
)
OUTPUT = Path(__file__).resolve().parents[1] / "Monocular" / "RealSense405_Color_640x480.yaml"


if __name__ == "__main__":
    main(default_device=COLOR_DEVICE, default_width=640, default_height=480,
         default_fourcc="YUYV", default_output=OUTPUT, expected_size=(640, 480),
         default_headless=True)
