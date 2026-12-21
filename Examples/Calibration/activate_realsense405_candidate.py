#!/usr/bin/env python3
"""Safely back up and activate a validated D405 RGB-D candidate YAML."""
import argparse
from pathlib import Path
import shutil
import sys
import tempfile

import cv2


def main():
    root = Path(__file__).resolve().parents[2]
    active = root / "Examples/RGB-D/RealSense405_SDK.yaml"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", nargs="?", type=Path,
                        default=root / "Examples/RGB-D/RealSense405_SDK_factory_focal.yaml")
    parser.add_argument("--yes", action="store_true", help="confirm replacing the active YAML")
    args = parser.parse_args()
    if not args.candidate.is_file():
        parser.error("Candidate YAML does not exist: {}".format(args.candidate))
    if not active.is_file():
        parser.error("Active YAML does not exist: {}".format(active))

    def read_storage(path):
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        if not storage.isOpened():
            raise ValueError("Cannot parse YAML: {}".format(path))
        keys = ("Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy",
                "Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2", "Camera1.k3")
        values = {key: float(storage.getNode(key).real()) for key in keys}
        values["Camera.width"] = int(storage.getNode("Camera.width").real())
        values["Camera.height"] = int(storage.getNode("Camera.height").real())
        values["Camera.RGB"] = int(storage.getNode("Camera.RGB").real())
        values["RGBD.DepthMapFactor"] = float(storage.getNode("RGBD.DepthMapFactor").real())
        storage.release()
        return values

    try:
        old = read_storage(active)
        new = read_storage(args.candidate)
    except ValueError as error:
        parser.error(str(error))
    for key in ("Camera.width", "Camera.height", "Camera.RGB", "RGBD.DepthMapFactor"):
        if new[key] != old[key]:
            parser.error("Refusing candidate: non-calibration runtime setting {} differs ({} vs {})".format(
                key, new[key], old[key]))
    if new["Camera.width"] != 640 or new["Camera.height"] != 480 or new["Camera.RGB"] != 0:
        parser.error("Candidate must target SDK BGR 640x480")
    if any(value != value or abs(value) == float("inf") for value in new.values() if isinstance(value, float)):
        parser.error("Candidate contains non-finite values")
    calibrationKeys = ("Camera1.fx", "Camera1.fy", "Camera1.cx", "Camera1.cy",
                       "Camera1.k1", "Camera1.k2", "Camera1.p1", "Camera1.p2", "Camera1.k3")
    if new["Camera1.fx"] <= 0 or new["Camera1.fy"] <= 0 or all(
            new[key] == old[key] for key in calibrationKeys):
        parser.error("Candidate camera calibration is invalid or identical to active YAML")

    backup = active.with_name("RealSense405_SDK.yaml.pre_candidate_backup")
    if backup.exists():
        parser.error("Refusing to overwrite existing backup: {}".format(backup))
    print("Active:   {}".format(active))
    print("Candidate:{}".format(args.candidate))
    print("The existing active YAML will be preserved as {}".format(backup.name))
    print("candidate intrinsics: fx={:.3f} fy={:.3f} cx={:.3f} cy={:.3f}".format(
        new["Camera1.fx"], new["Camera1.fy"], new["Camera1.cx"], new["Camera1.cy"]))
    if not args.yes:
        print("Not activated. Run again with --yes only after accepting the RGB-D plane/alignment validation.")
        return 0

    shutil.copy2(active, backup)
    with tempfile.NamedTemporaryFile(mode="wb", dir=str(active.parent), prefix=active.name + ".",
                                     delete=False) as temporary:
        tempPath = Path(temporary.name)
        temporary.write(args.candidate.read_bytes())
        temporary.flush()
    tempPath.replace(active)
    print("Activated candidate. Previous active YAML backed up to {}".format(backup))
    return 0


if __name__ == "__main__":
    sys.exit(main())