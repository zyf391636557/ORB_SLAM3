#!/usr/bin/env python3
"""从 D405 SDK 彩色流 PNG 标定 RGB-D YAML：相机内角点为 9x6。"""
import argparse
from pathlib import Path
import re

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", type=Path, help="capture_realsense405_sdk 采集的图片目录")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[1] /
                        "RGB-D" / "RealSense405_SDK.yaml")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("输出已存在，请先备份后手动删除：{}".format(args.output))
    files = sorted(args.images.glob("*.png"))
    world = np.zeros((54, 3), np.float32)
    world[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2)
    objects, observations = [], []
    for file in files:
        frame = cv2.imread(str(file))
        if frame is None or frame.shape[:2] != (480, 640):
            print("跳过非 640x480 图像：{}".format(file))
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, (9, 6))
        if found:
            cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            observations.append(corners)
            objects.append(world.copy())
    if len(objects) < 20:
        parser.error("至少需要 20 张有效棋盘格图像，目前只有 {} 张".format(len(objects)))
    rms, matrix, dist, _, _ = cv2.calibrateCamera(objects, observations, (640, 480), None, None)
    if not np.isfinite(matrix).all() or not np.isfinite(dist).all() or rms > 1.5:
        parser.error("标定误差过大或结果无效，RMS={:.3f} px，请重新采集".format(rms))
    values = dict(zip(("Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy",
                       "Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2", "Camera1.k3"),
                      (matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2], *dist.ravel()[:5])))
    template = Path(__file__).resolve().parents[1] / "RGB-D" / "RealSense405_SDK_template.yaml"
    text = template.read_text()
    for name, value in values.items():
        text, count = re.subn(r"^" + re.escape(name) + r":.*$", "{}: {:.10g}".format(name, value),
                              text, count=1, flags=re.MULTILINE)
        if count != 1:
            raise RuntimeError("模板缺少 {}".format(name))
    args.output.write_text(text)
    print("RMS={:.3f} px，已保存 {}（{} 张图像）".format(rms, args.output, len(objects)))


if __name__ == "__main__":
    main()