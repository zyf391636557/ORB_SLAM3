#!/usr/bin/env python3
"""用 USB 相机和棋盘格标定 ORB-SLAM3 单目相机。按 s 采样，按 q 计算。"""

import argparse
from pathlib import Path
import re
import time

import cv2
import numpy as np


EXAMPLES = Path(__file__).resolve().parents[1]
TEMPLATE = EXAMPLES / "Monocular" / "TUM1.yaml"


def save_settings(path, camera_matrix, distortion, width, height, fps):
    """沿用仓库的 ORB/Viewer 设置，只替换本相机的标定参数。"""
    values = {
        "Camera1.fx": camera_matrix[0, 0],
        "Camera1.fy": camera_matrix[1, 1],
        "Camera1.cx": camera_matrix[0, 2],
        "Camera1.cy": camera_matrix[1, 2],
        "Camera1.k1": distortion[0],
        "Camera1.k2": distortion[1],
        "Camera1.p1": distortion[2],
        "Camera1.p2": distortion[3],
        "Camera1.k3": distortion[4],
        "Camera.fps": fps,
        "Camera.RGB": 0,  # OpenCV VideoCapture 输出 BGR
        "Camera.width": width,
        "Camera.height": height,
    }
    text = TEMPLATE.read_text(encoding="utf-8")
    for key, value in values.items():
        text, count = re.subn(
            r"^" + re.escape(key) + r":.*$",
            lambda match, key=key, value=value: "{}: {}".format(key, value),
            text,
            count=1,
            flags=re.MULTILINE,
        )
        if count != 1:
            raise RuntimeError("标定模板缺少 {}".format(key))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def main(default_device="0", default_width=1280, default_height=720,
         default_fourcc="MJPG", default_output=None, expected_size=(1280, 720),
         default_headless=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=default_device,
                        help="相机编号或 /dev/v4l/by-id/ 路径（默认 {}）".format(default_device))
    parser.add_argument("--width", type=int, default=default_width,
                        help="采集宽度，默认 {}".format(default_width))
    parser.add_argument("--height", type=int, default=default_height,
                        help="采集高度，默认 {}".format(default_height))
    parser.add_argument("--fourcc", default=default_fourcc,
                        help="V4L2 图像格式，默认 {}".format(default_fourcc))
    parser.add_argument("--fps", type=int, default=30, help="采集帧率，默认 30")
    parser.add_argument("--cols", type=int, default=9, help="棋盘格内角点列数，默认 9")
    parser.add_argument("--rows", type=int, default=6, help="棋盘格内角点行数，默认 6")
    parser.add_argument("--min-samples", type=int, default=20, help="最少有效采样数，默认 20")
    parser.add_argument("--max-samples", type=int, default=30,
                        help="无窗口模式采满后自动计算，默认 30")
    parser.add_argument("--headless", action="store_true", default=default_headless,
                        help="不创建图形窗口，自动采样（RealSense 默认启用）")
    parser.add_argument("--gui", action="store_false", dest="headless",
                        help="使用图形窗口，按 s 采样、q 结束；容器 X11 可能不支持")
    parser.add_argument(
        "--output", type=Path,
        default=default_output or EXAMPLES / "Monocular" / "USB_1280x720.yaml",
        help="ORB-SLAM3 配置文件输出路径",
    )
    parser.add_argument("--force", action="store_true", help="允许覆盖现有配置文件")
    args = parser.parse_args()

    if min(args.width, args.height, args.fps, args.cols, args.rows,
           args.min_samples, args.max_samples) <= 0:
        parser.error("分辨率、帧率、角点数和采样数必须大于 0")
    if args.max_samples < args.min_samples:
        parser.error("--max-samples 不能小于 --min-samples")
    if (args.width, args.height) != expected_size:
        parser.error("当前 SLAM 示例要求 {}x{}，请使用默认分辨率".format(*expected_size))
    if len(args.fourcc) != 4:
        parser.error("--fourcc 必须是四字符格式，例如 MJPG 或 YUYV")
    if args.output.exists() and not args.force:
        parser.error("输出文件已存在：{}（如需覆盖请加 --force）".format(args.output))

    device = int(args.device) if args.device.isdigit() else args.device
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not camera.isOpened():
        parser.error("无法打开 {}".format(args.device))
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    camera.set(cv2.CAP_PROP_FPS, args.fps)
    actual_fourcc = int(camera.get(cv2.CAP_PROP_FOURCC))
    actual_fourcc = "".join(chr((actual_fourcc >> (8 * i)) & 0xFF) for i in range(4))
    if actual_fourcc != args.fourcc:
        camera.release()
        parser.error("实际格式为 {}，不是 {}".format(actual_fourcc, args.fourcc))

    pattern = (args.cols, args.rows)
    object_points = np.zeros((args.cols * args.rows, 3), np.float32)
    object_points[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2)
    all_object_points = []
    all_image_points = []
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    size = None

    print("请使用 {}x{} 个内角点的棋盘格；变换距离、倾角和画面位置。".format(*pattern), flush=True)
    if args.headless:
        print("无窗口自动采集：移动棋盘格至不同位置和倾角；采满 {} 张自动计算，"
              "或至少 {} 张后按 Ctrl+C 结束。".format(
                  args.max_samples, args.min_samples), flush=True)
    else:
        print("角点识别成功时按 s 采样；至少 {} 张后按 q 计算。".format(
            args.min_samples), flush=True)
    last_capture = 0.0
    last_pose = None
    last_hint = time.monotonic()
    try:
        while True:
            ok, frame = camera.read()
            if not ok or frame is None:
                raise RuntimeError("相机取帧失败，请检查设备是否被其他程序占用")
            size = (frame.shape[1], frame.shape[0])
            if size != (args.width, args.height):
                raise RuntimeError("实际输出 {}x{}，不是 {}x{}".format(
                    *size, args.width, args.height))

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(
                gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
            )
            if found:
                corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            if args.headless:
                now = time.monotonic()
                if found:
                    points = corners.reshape(-1, 2)
                    center = points.mean(axis=0) / np.array(size)
                    span = (points.max(axis=0) - points.min(axis=0)) / np.array(size)
                    pose = np.concatenate((center, span))
                    diverse = last_pose is None or (
                        np.linalg.norm(pose[:2] - last_pose[:2]) >= 0.06 or
                        np.linalg.norm(pose[2:] - last_pose[2:]) >= 0.08
                    )
                    if now - last_capture >= 0.8 and diverse:
                        all_object_points.append(object_points.copy())
                        all_image_points.append(corners.copy())
                        last_capture, last_pose = now, pose
                        print("已采集 {}/{} 张（移动或倾斜棋盘格继续采样）".format(
                            len(all_image_points), args.max_samples), flush=True)
                        if len(all_image_points) >= args.max_samples:
                            break
                if not found and now - last_hint >= 5.0:
                    print("尚未识别 9x6 内角点；请展示完整棋盘格、调整距离和光照。",
                          flush=True)
                    last_hint = now
            else:
                if found:
                    cv2.drawChessboardCorners(frame, pattern, corners, found)
                cv2.putText(frame, "saved: {}  s=save q=finish".format(len(all_image_points)),
                            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
                cv2.imshow("USB camera calibration", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("s") and found:
                    all_object_points.append(object_points.copy())
                    all_image_points.append(corners.copy())
                    print("已采集 {} 张".format(len(all_image_points)))
                elif key == ord("s"):
                    print("未检测到棋盘格，请调整角度、光照或核对内角点数")
                elif key == ord("q"):
                    break
    except KeyboardInterrupt:
        print("\n采集结束，共 {} 张有效画面。".format(len(all_image_points)), flush=True)
    finally:
        camera.release()
        if not args.headless:
            cv2.destroyAllWindows()

    if len(all_image_points) < args.min_samples:
        raise RuntimeError("仅有 {} 张有效画面，不足 {} 张；未写入配置".format(
            len(all_image_points), args.min_samples))

    rms, matrix, coefficients, _, _ = cv2.calibrateCamera(
        all_object_points, all_image_points, size, None, None
    )
    distortion = coefficients.ravel()
    print("重投影 RMS（像素）: {:.4f}".format(rms))
    print("fx={:.6f} fy={:.6f} cx={:.6f} cy={:.6f}".format(
        matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]))
    print("k1={:.6f} k2={:.6f} p1={:.6f} p2={:.6f} k3={:.6f}".format(*distortion[:5]))
    if rms > 1.0:
        print("警告：RMS 偏大；建议重新拍摄清晰且覆盖画面各位置的棋盘格。")
    save_settings(args.output, matrix, distortion, args.width, args.height, args.fps)
    print("已保存 ORB-SLAM3 配置：{}".format(args.output))


if __name__ == "__main__":
    main()