"""Regression check for the recorded FC-IMU landing drift.

Align only the earlier maneuver, then measure the held-out stationary tail.
Truth is used exclusively here for evaluation, never supplied to OpenVINS.
The 0.25 m bound is an experiment acceptance criterion, not a safety guarantee.
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

from evaluate_replay import errors, rigid_fit


def check(run, trajectory):
    rows = [r for r in csv.DictReader(Path(trajectory).open()) if r["initialized"] == "1"]
    t = np.array([float(r["t_imu"]) for r in rows])
    p = np.array([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
    gt = np.loadtxt(Path(run) / "truth.csv", delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    if not len(t) or not np.isfinite(p).all():
        raise ValueError("missing/invalid estimates")
    valid = (t > gt[0, 0]) & (t < gt[-1, 0])
    t = t[valid]
    p = p[valid]
    truth = np.column_stack([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)])
    fit = (t >= 46.7) & (t < 63.3)
    tail = (t >= 105) & (t < 130)
    if fit.sum() < 100 or tail.sum() < 400:
        raise ValueError("insufficient evaluation coverage")
    rotation, translation = rigid_fit(p[fit], truth[fit])
    e = np.linalg.norm(p @ rotation.T + translation - truth, axis=1)
    result = {
        "fit_interval_s": [46.7, 63.3],
        "held_out_interval_s": [105, 130],
        "tail_error": errors(e[tail]),
        "tail_samples": int(tail.sum()),
    }
    result["passed"] = result["tail_error"]["max_m"] < 0.25
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("trajectory")
    parser.add_argument("--output")
    args = parser.parse_args()
    result = check(args.run, args.trajectory)
    text = json.dumps(result, indent=2) + "\n"
    if args.output:
        Path(args.output).write_text(text)
    print(text)
    sys.exit(0 if result["passed"] else 1)
