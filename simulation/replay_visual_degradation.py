"""Controlled image degradations using a preserved FC-IMU flight recording.

These image-space proxies isolate feature loss, illumination and foreground
motion. They are not a physical renderer of water, waves or reflected light.
Original images and timestamps remain untouched; only a five-second window
is transformed. Run after live flights to avoid competing for estimator CPU.
"""

import argparse
import csv
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

import cv2
import numpy as np

ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")


def transform(image, case, t):
    if case == "featureless":
        return np.full_like(image, 127)
    if case == "dim":
        return np.round(image.astype(float) * 0.04).astype(np.uint8)
    if case == "moving-foreground":
        # A textured panel translates independently of the static scene. It
        # obscures much of the view and provides internally coherent bad tracks.
        result = image.copy()
        height, width = image.shape
        panel_width = int(width * 0.7)
        panel_height = int(height * 0.8)
        yy, xx = np.indices((panel_height, panel_width))
        panel = np.where(((xx // 18) + (yy // 18)) % 2, 230, 25).astype(np.uint8)
        left = round((width - panel_width) * (0.5 + 0.5 * np.sin(2 * np.pi * (t - 80) / 2)))
        top = (height - panel_height) // 2
        result[top : top + panel_height, left : left + panel_width] = panel
        return result
    raise ValueError("unknown transformation")


def run(run_path):
    source = Path(run_path).resolve()
    base = source / "visual-degradation"
    base.mkdir(exist_ok=False)
    camera = source / "fc-input/mav0/cam0"
    rows = [
        row
        for row in csv.reader((camera / "data.csv").open())
        if row and not row[0].startswith("#")
    ]
    for case in ["control", "featureless", "dim", "moving-foreground"]:
        dest = base / case
        (dest / "mav0/cam0/data").mkdir(parents=True)
        shutil.copytree(source / "fc-vio-config", dest / "config")
        (dest / "mav0/imu0").symlink_to(source / "fc-input/mav0/imu0", target_is_directory=True)
        shutil.copyfile(camera / "data.csv", dest / "mav0/cam0/data.csv")
        modified = []
        for stamp, name in rows:
            t = int(stamp) * 1e-9
            original = camera / "data" / name
            output = dest / "mav0/cam0/data" / name
            if case != "control" and 80 <= t < 85:
                image = cv2.imread(str(original), cv2.IMREAD_GRAYSCALE)
                if image is None:
                    raise ValueError("unreadable image: " + str(original))
                if not cv2.imwrite(str(output), transform(image, case, t)):
                    raise RuntimeError("image write failed")
                modified.append(
                    dict(
                        timestamp_ns=int(stamp),
                        sha256=hashlib.sha256(output.read_bytes()).hexdigest(),
                    )
                )
            else:
                output.symlink_to(original)
        cmd = [
            str(ROOT / "build/openvins/run_euroc_mono"),
            str(dest / "config/estimator_config.yaml"),
            str(dest / "mav0"),
            str(dest / "trajectory.csv"),
        ]
        manifest = dict(
            case=case,
            interval_s=[80, 85],
            source_run=str(source),
            input_images=len(rows),
            modified=modified,
            command=cmd,
            truth_input=False,
            scope="image-space proxy; not physically simulated water or illumination",
            imu_sha256=hashlib.sha256(
                (source / "fc-input/mav0/imu0/data.csv").read_bytes()
            ).hexdigest(),
        )
        (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        with (dest / "replay.log").open("w") as log:
            result = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=180)
        (dest / "execution.json").write_text(json.dumps({"exit_code": result.returncode}) + "\n")
        print(case, result.returncode, flush=True)
        if result.returncode:
            raise RuntimeError("failed replay: " + case)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    run(a.run)
