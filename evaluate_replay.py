"""Measure replay coverage and metric trajectory error against EuRoC truth.

A VIO world's origin/yaw are arbitrary. Fit a rigid (SE3) transform, NEVER scale.
Report both whole-run alignment and an early-window alignment evaluated later;
the latter exposes drift that a whole-run fit can partly conceal.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def rigid_fit(estimate, truth):
    a = estimate - estimate.mean(0)
    b = truth - truth.mean(0)
    u, s, vt = np.linalg.svd(a.T @ b)
    if s[1] < 1e-8:
        raise ValueError("alignment motion is degenerate")
    correction = np.eye(3)
    correction[-1, -1] = np.linalg.det(vt.T @ u.T)
    r = vt.T @ correction @ u.T
    return r, truth.mean(0) - r @ estimate.mean(0)


def errors(v):
    return dict(rmse_m=float(np.sqrt(np.mean(v * v))), max_m=float(v.max()), final_m=float(v[-1]))


def evaluate(trajectory, truth_path, output, alignment_seconds=30):
    rows = list(csv.DictReader(Path(trajectory).open()))
    if not rows:
        raise ValueError("empty replay")
    ready = [r for r in rows if r["initialized"] == "1"]
    if not ready:
        raise ValueError("replay never initialized")
    # Count stale states rather than quietly treating them as fresh estimates.
    fresh = []
    previous = -np.inf
    stale = 0
    for r in ready:
        t = float(r["state_time"])
        if t <= previous:
            stale += 1
            continue
        previous = t
        fresh.append(r)
    t = np.array([float(r["t_imu"]) for r in fresh])
    p = np.array([[float(r[k]) for k in ["x", "y", "z"]] for r in fresh])
    if not np.isfinite(p).all():
        raise ValueError("non-finite estimate")
    gt = np.loadtxt(truth_path, delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    if not np.all(np.diff(gt[:, 0]) > 0):
        raise ValueError("unordered truth")
    idx = np.searchsorted(gt[:, 0], t)
    safe = np.clip(idx, 1, len(gt) - 1)
    # Interpolate only within closely spaced truth samples; never extrapolate.
    valid = (idx > 0) & (idx < len(gt)) & (gt[safe, 0] - gt[safe - 1, 0] < 0.02)
    t = t[valid]
    p = p[valid]
    if len(t) < 20:
        raise ValueError("insufficient truth overlap")
    truth = np.column_stack([np.interp(t, gt[:, 0], gt[:, j]) for j in [1, 2, 3]])
    r, b = rigid_fit(p, truth)
    aligned = p @ r.T + b
    # Stationary initialization can precede visual updates by a long pre-arm
    # wait. Start the alignment window at visual readiness, not at static ZUPT.
    visual = [r for r in fresh if r.get("visual_ready", "1") == "1"]
    if not visual:
        raise ValueError("no visually ready state for alignment")
    alignment_start = max(t[0], float(visual[0]["t_imu"]))
    fit = (t >= alignment_start) & (t <= alignment_start + alignment_seconds)
    held = t > alignment_start + alignment_seconds
    if fit.sum() < 10 or held.sum() < 10:
        raise ValueError("insufficient held-out data")
    early_r, early_b = rigid_fit(p[fit], truth[fit])
    early = p @ early_r.T + early_b
    error = np.linalg.norm(aligned - truth, axis=1)
    drift = np.linalg.norm(early - truth, axis=1)
    support_available = all("msckf_features" in row and "slam_features" in row for row in rows)
    supported = (
        sum(int(row["msckf_features"]) + int(row["slam_features"]) >= 10 for row in rows)
        if support_available
        else None
    )
    summary = dict(
        visual_support_rows=supported,
        fresh_state_scope="Fresh timestamp does not imply accepted visual updates or a healthy estimate",
        input_images=len(rows),
        initialized_rows=len(ready),
        fresh_states=len(fresh),
        stale_states=stale,
        truth_matched_states=len(t),
        fresh_fraction=len(fresh) / len(rows),
        initialization_delay_s=float(ready[0]["t_camera"]) - float(rows[0]["t_camera"]),
        max_fresh_state_gap_s=float(np.diff([float(x["state_time"]) for x in fresh]).max()),
        alignment="SE3, fixed unit scale; IMU position; estimated camera-IMU offset applied",
        whole_run_alignment=errors(error),
        early_alignment_seconds=alignment_seconds,
        early_alignment_start_s=float(alignment_start),
        visual_readiness_delay_s=float(visual[0]["t_camera"]) - float(rows[0]["t_camera"]),
        held_out_error=errors(drift[held]),
        camera_processing_ms_p50=float(np.median([float(x["processing_ms"]) for x in rows])),
        camera_processing_ms_p95=float(
            np.percentile([float(x["processing_ms"]) for x in rows], 95)
        ),
    )
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout="constrained")
    axes[0].plot(truth[:, 0], truth[:, 1], label="Truth")
    axes[0].plot(aligned[:, 0], aligned[:, 1], label="VIO (whole-run SE3)")
    axes[0].set(xlabel="X (m)", ylabel="Y (m)", title="IMU trajectory, unit scale")
    axes[0].axis("equal")
    axes[0].legend()
    axes[1].plot(t - t[0], error, label="Whole-run alignment")
    axes[1].plot(t - t[0], drift, label="Early-window alignment")
    axes[1].axvline(alignment_start - t[0] + alignment_seconds, color="gray", linestyle="--")
    axes[1].set(xlabel="Time since first truth match (s)", ylabel="Position error (m)")
    axes[1].legend()
    fig.savefig(output / "trajectory.png", dpi=160)
    plt.close(fig)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("trajectory")
    parser.add_argument("truth")
    parser.add_argument("output")
    args = parser.parse_args()
    evaluate(args.trajectory, args.truth, args.output)
