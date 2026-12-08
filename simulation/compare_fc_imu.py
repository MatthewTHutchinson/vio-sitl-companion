"""Estimate an effective FC-send-time to simulator-sample-time offset from motion.

This combines clock offset, sampling delay, and filtering delay. It is NOT a
hardware clock calibration or proof that MAVLink exposes acquisition time.
Fit on the first half; report held-out residuals on the second half.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def fit_offset(ft, fg, st, sg):
    if len(ft) < 100 or np.linalg.norm(np.std(fg, axis=0)) < 0.02:
        raise ValueError("insufficient rotational excitation to identify timing")
    # Use an identical supported interval for every candidate shift.
    keep = (ft > st[0] + 0.25) & (ft < st[-1] - 0.25)
    ft = ft[keep]
    fg = fg[keep]
    mid = (ft[0] + ft[-1]) / 2
    train = ft <= mid
    valid = ~train
    if min(train.sum(), valid.sum()) < 50:
        raise ValueError("insufficient temporal coverage")
    if min(np.linalg.norm(np.std(fg[mask], axis=0)) for mask in [train, valid]) < 0.02:
        raise ValueError("both timing-fit and held-out windows need rotation")
    offsets = np.arange(-0.2, 0.2001, 0.001)
    loss = []
    for shift in offsets:
        pred = np.column_stack([np.interp(ft + shift, st, sg[:, i]) for i in range(3)])
        loss.append(np.mean((pred[train] - fg[train]) ** 2))
    index = int(np.argmin(loss))
    offset = offsets[index]
    if index in [0, len(offsets) - 1]:
        raise ValueError("optimum at search boundary; timing unresolved")
    prediction = np.column_stack([np.interp(ft + offset, st, sg[:, i]) for i in range(3)])
    return {
        "effective_offset_s": float(offset),
        "convention": "sim_sample_time = FC_message_time + offset",
        "train_gyro_rmse_radps": float(np.sqrt(np.mean((prediction[train] - fg[train]) ** 2))),
        "held_out_gyro_rmse_radps": float(np.sqrt(np.mean((prediction[valid] - fg[valid]) ** 2))),
        "train_samples": int(train.sum()),
        "held_out_samples": int(valid.sum()),
        "zero_offset_train_rmse_radps": float(np.sqrt(loss[len(offsets) // 2])),
        "scope": "effective timing/filter delay in this simulation; no independent clock or sample latency proof",
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("fc_csv")
    p.add_argument("sim_csv")
    p.add_argument("output")
    a = p.parse_args()
    rows = [r for r in csv.DictReader(Path(a.fc_csv).open()) if r["type"] == "HIGHRES_IMU"]
    ft = np.array([float(r["message_time_us"]) * 1e-6 for r in rows])
    fg = np.array([[float(r[k]) for k in ["gx_rad_s", "gy_rad_s", "gz_rad_s"]] for r in rows])
    sim = np.loadtxt(a.sim_csv, delimiter=",", comments="#")
    result = fit_offset(ft, fg, sim[:, 0] * 1e-9, sim[:, 1:4])
    Path(a.output).write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
