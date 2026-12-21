#!/usr/bin/env python3
"""Compare free and fixed-RealSense-focal calibrations with a deterministic holdout set."""
import argparse
from pathlib import Path
import re

import cv2
import numpy as np


FACTORY_K = np.array([[437.648, 0.0, 326.184],
                      [0.0, 437.190, 243.971],
                      [0.0, 0.0, 1.0]], dtype=np.float64)
PATTERN = (9, 6)


def collect_observations(image_dir):
    files = sorted(image_dir.glob("*.png"), key=lambda p: int(p.stem.rsplit("_", 1)[-1]))
    world = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    world[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2)
    samples = []
    for path in files:
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (480, 640):
            print("Skip non-640x480 image:", path)
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, PATTERN)
        if not found:
            print("Skip: chessboard not detected:", path.name)
            continue
        cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4))
        points = corners.reshape(-1, 2)
        # Deterministic even/odd frame split keeps adjacent captures in both sets.
        index = int(path.stem.rsplit("_", 1)[-1])
        R_in = (points[:, 0].max() - points[:, 0].min()) / 640.0
        T_in = (points[:, 1].max() - points[:, 1].min()) / 480.0
        samples.append({"name": path.name, "index": index, "obj": world.copy(),
                        "img": corners.copy(), "points": points,
                        "edge": max(R_in, T_in)})
    return samples


def fit(samples, fixed_factory_focal):
    objects = [sample["obj"] for sample in samples]
    images = [sample["img"] for sample in samples]
    if fixed_factory_focal:
        initial = FACTORY_K.copy()
        flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
        result = cv2.calibrateCamera(objects, images, (640, 480), initial,
                                     np.zeros((1, 5), np.float64), flags=flags)
    else:
        result = cv2.calibrateCamera(objects, images, (640, 480), None, None)
    return result[1], result[2], result[3], result[4]


def residual_metrics(samples, K, D, rvecs, tvecs):
    vector_errors, edge_errors, per_view = [], [], []
    for sample, rvec, tvec in zip(samples, rvecs, tvecs):
        predicted, _ = cv2.projectPoints(sample["obj"], rvec, tvec, K, D)
        residual = sample["points"] - predicted.reshape(-1, 2)
        magnitude = np.linalg.norm(residual, axis=1)
        vector_errors.extend(magnitude.tolist())
        x = sample["points"][:, 0]
        y = sample["points"][:, 1]
        outer = (x < 0.15 * 640) | (x > 0.85 * 640) | \
            (y < 0.15 * 480) | (y > 0.85 * 480)
        if np.any(outer):
            edge_errors.extend(magnitude[outer].tolist())
        per_view.append(float(np.sqrt(np.mean(magnitude ** 2))))
    rms = float(np.sqrt(np.mean(np.square(vector_errors)))) if vector_errors else float("inf")
    edge_rms = float(np.sqrt(np.mean(np.square(edge_errors)))) if edge_errors else None
    return rms, edge_rms, per_view


def write_candidate(template_path, output_path, K, D, overwrite=False):
    if output_path.exists() and not overwrite:
        raise FileExistsError("Candidate already exists; move it aside before regenerating: {}".format(output_path))
    text = template_path.read_text(encoding="utf-8")
    values = dict(zip(("Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy",
                       "Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2", "Camera1.k3"),
                      (K[0, 0], K[1, 1], K[0, 2], K[1, 2], *D.ravel()[:5])))
    for name, value in values.items():
        text, count = re.subn(r"^" + re.escape(name) + r":.*$",
                              "{}: {:.12g}".format(name, value), text,
                              count=1, flags=re.MULTILINE)
        if count != 1:
            raise RuntimeError("Missing YAML template field: {}".format(name))
    yamlHeader = "%YAML:1.0\n"
    if not text.startswith(yamlHeader):
        raise RuntimeError("Candidate template must start with %YAML:1.0")
    text = (yamlHeader +
            "# Candidate only: factory focal length fixed, remaining OpenCV Brown parameters refit.\n"
            "# Compare against held-out image errors and RGB-D plane/alignment tests before use.\n" +
            text[len(yamlHeader):])
    output_path.write_text(text, encoding="utf-8")


def load_yaml_camera(path):
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise RuntimeError("Cannot read baseline camera YAML: {}".format(path))
    def value(key):
        return float(storage.getNode(key).real())
    K = np.array([[value("Camera1.fx"), 0, value("Camera1.cx")],
                  [0, value("Camera1.fy"), value("Camera1.cy")],
                  [0, 0, 1]], dtype=np.float64)
    D = np.array([[value(key) for key in
                   ("Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2", "Camera1.k3")]],
                 dtype=np.float64)
    storage.release()
    return K, D


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", type=Path)
    parser.add_argument("--template", type=Path,
                        default=Path(__file__).resolve().parents[1] / "RGB-D" / "RealSense405_SDK_template.yaml")
    parser.add_argument("--candidate", type=Path,
                        default=Path(__file__).resolve().parents[1] / "RGB-D" / "RealSense405_SDK_factory_focal.yaml")
    parser.add_argument("--baseline", type=Path,
                        default=Path(__file__).resolve().parents[1] / "RGB-D" / "RealSense405_SDK.yaml.backup",
                        help="existing YAML compared on the same held-out views")
    parser.add_argument("--report", type=Path,
                        default=Path(__file__).resolve().parents[1] / "RGB-D" / "RealSense405_calibration_comparison.txt")
    parser.add_argument("--force-report", action="store_true",
                        help="overwrite the comparison report")
    parser.add_argument("--max-regression-px", type=float, default=0.05,
                        help="maximum allowed held-out RMS regression vs free fit")
    parser.add_argument("--force-candidate", action="store_true",
                        help="overwrite the factory-focal candidate YAML, never the current YAML")
    args = parser.parse_args()
    samples = collect_observations(args.images)
    if len(samples) < 20:
        parser.error("Need at least 20 detected 9x6 boards; got {}".format(len(samples)))
    train = [sample for sample in samples if sample["index"] % 2 == 0]
    test = [sample for sample in samples if sample["index"] % 2 == 1]
    if len(train) < 10 or len(test) < 8:
        parser.error("Need at least 10 train and 8 held-out views")

    freeK, freeD, freeR, freeT = fit(train, False)
    fixedK, fixedD, fixedR, fixedT = fit(train, True)
    freeTrain = residual_metrics(train, freeK, freeD, freeR, freeT)
    fixedTrain = residual_metrics(train, fixedK, fixedD, fixedR, fixedT)
    freeTest = residual_metrics(test, freeK, freeD, freeR, freeT)
    # Estimate each held-out board pose with intrinsics fixed, then measure its residual.
    def heldout_metrics(K, D):
        rvecs, tvecs = [], []
        for sample in test:
            ok, rvec, tvec = cv2.solvePnP(sample["obj"], sample["img"], K, D)
            if not ok:
                raise RuntimeError("solvePnP failed for " + sample["name"])
            rvecs.append(rvec); tvecs.append(tvec)
        return residual_metrics(test, K, D, rvecs, tvecs)
    freeTest = heldout_metrics(freeK, freeD)
    fixedTest = heldout_metrics(fixedK, fixedD)
    baselineK, baselineD = load_yaml_camera(args.baseline)
    baselineTest = heldout_metrics(baselineK, baselineD)

    print("Detected views: {} (train {}, held-out {})".format(len(samples), len(train), len(test)))
    print("Held-out board footprint max dimension (% image): min/median/max = {:.3f}/{:.3f}/{:.3f}".format(
        min(s["edge"] for s in test), np.median([s["edge"] for s in test]), max(s["edge"] for s in test)))
    for label, K, D, trainMetrics, testMetrics in (
        ("free", freeK, freeD, freeTrain, freeTest),
        ("fixed SDK focal", fixedK, fixedD, fixedTrain, fixedTest)):
        edgeText = ("{:.4f}px".format(testMetrics[1]) if testMetrics[1] is not None
                    else "N/A (no held-out corners in outer 15%)")
        print("{}: train RMS {:.4f}px, held-out RMS {:.4f}px, held-out outer-15% RMS {}".format(
            label, trainMetrics[0], testMetrics[0], edgeText))
        print("  fx={:.3f} fy={:.3f} cx={:.3f} cy={:.3f}".format(
            K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
    baselineEdge = ("{:.4f}px".format(baselineTest[1]) if baselineTest[1] is not None
                    else "N/A (no held-out corners in outer 15%)")
    print("baseline {}: held-out RMS {:.4f}px, held-out outer-15% RMS {}".format(
        args.baseline, baselineTest[0], baselineEdge))

    regression = fixedTest[0] - freeTest[0]
    if fixedTest[0] > baselineTest[0] + args.max_regression_px:
        print("RECOMMENDATION: fixed-focal candidate is worse than baseline by {:.4f}px; keep baseline.".format(
            fixedTest[0] - baselineTest[0]))
    elif fixedTest[1] is None or baselineTest[1] is None:
        print("RECOMMENDATION: fixed-focal RMS is not worse than baseline, but edge evidence is unavailable; collect edge views before selecting.")
    elif fixedTest[1] > baselineTest[1] + args.max_regression_px:
        print("RECOMMENDATION: fixed-focal outer-15% residual is worse; keep baseline or collect more edge views.")
    else:
        print("RECOMMENDATION: fixed-focal candidate has lower held-out RMS/edge RMS than baseline; it is the preferred calibration for RGB-D plane/alignment validation.")

    if args.report.exists() and not args.force_report:
        raise FileExistsError("Comparison report exists; pass --force-report to replace it: {}".format(args.report))
    args.report.write_text(
        "views={} train={} heldout={} baseline={}\n"
        "free_train_rms_px={:.8f} free_heldout_rms_px={:.8f} free_heldout_outer15_rms_px={}\n"
        "fixed_train_rms_px={:.8f} fixed_heldout_rms_px={:.8f} fixed_heldout_outer15_rms_px={}\n"
        "baseline_heldout_rms_px={:.8f} baseline_heldout_outer15_rms_px={}\n"
        .format(len(samples), len(train), len(test), args.baseline, freeTrain[0], freeTest[0],
            "N/A" if freeTest[1] is None else "{:.8f}".format(freeTest[1]),
            fixedTrain[0], fixedTest[0],
            "N/A" if fixedTest[1] is None else "{:.8f}".format(fixedTest[1]),
            baselineTest[0], "N/A" if baselineTest[1] is None else "{:.8f}".format(baselineTest[1])),
        encoding="utf-8")
    print("Wrote comparison report: {}".format(args.report))
    if args.candidate.exists() and not args.force_candidate:
        print("Candidate already exists; kept unchanged: {}".format(args.candidate))
        print("Use --force-candidate only if you intentionally want to replace that candidate.")
    else:
        write_candidate(args.template, args.candidate, fixedK, fixedD,
                        overwrite=args.force_candidate)
        print("Wrote factory-focal candidate; current YAML was not modified: {}".format(args.candidate))


if __name__ == "__main__":
    main()
