"""Inspect acquisition cadence and image/IMU temporal coverage.

This establishes simulation-clock consistency, not FC sensor-acquisition timing.
A stationary sequence cannot identify latency by correlating motion signals.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def cadence(t):
    d = np.diff(t) * 1e-9
    return {
        "samples": len(t),
        "duration_s": float((t[-1] - t[0]) * 1e-9),
        "median_hz": float(1 / np.median(d)),
        "max_gap_ms": float(d.max() * 1000),
        "nonincreasing": int((d <= 0).sum()),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("sensor_directory")
    args = p.parse_args()
    r = Path(args.sensor_directory)
    with (r / "mav0/cam0/data.csv").open() as f:
        rows = [row for row in csv.reader(f) if row and not row[0].startswith("#")]
    cam = np.array([int(row[0]) for row in rows], dtype=np.int64)
    missing = [row[1] for row in rows if not (r / "mav0/cam0/data" / row[1]).is_file()]
    imu = np.loadtxt(r / "mav0/imu0/data.csv", delimiter=",", comments="#")
    it = imu[:, 0].astype(np.int64)
    idx = np.searchsorted(it, cam)
    clipped = np.clip(idx, 1, len(it) - 1)
    nearest = np.minimum(abs(cam - it[clipped]), abs(cam - it[clipped - 1]))
    summary = {
        "camera": cadence(cam),
        "imu": cadence(it),
        "missing_image_files": missing,
        "images_with_imu_bracket": int(((idx > 0) & (idx < len(it))).sum()),
        "max_nearest_imu_distance_ms": float(nearest.max() * 1e-6),
        "mean_acceleration_mps2": imu[:, 4:7].mean(0).tolist(),
        "mean_gyro_radps": imu[:, 1:4].mean(0).tolist(),
        "scope": "stationary simulation; FC MAVLink timestamps are send time, not proven acquisition time",
    }
    (r / "timing-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
