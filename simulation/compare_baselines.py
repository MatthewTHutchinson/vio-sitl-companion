"""Compare camera-only VO, uncorrected IMU, and OpenVINS on one recorded flight.

Fit frames only on the GPS alignment flight; evaluate later states held out.
Monocular VO alone needs an explicitly disclosed Sim(3) scale fit. IMU/VIO keep
unit scale. Compare camera VO to camera-center truth and IMU/VIO to IMU truth.
ORB's exported trajectory is offline/map-refined, not causal online telemetry.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from evaluate_replay import errors, rigid_fit
from simulation.export_truth import rotate


def fit_similarity(estimate, truth):
    a = estimate - estimate.mean(0)
    b = truth - truth.mean(0)
    u, s, vt = np.linalg.svd(a.T @ b)
    if s[1] < 1e-8:
        raise ValueError("degenerate scale/rotation alignment")
    d = np.eye(3)
    d[-1, -1] = np.linalg.det(vt.T @ u.T)
    r = vt.T @ d @ u.T
    scale = float(np.sum(s * np.diag(d)) / np.sum(a * a))
    if scale <= 0:
        raise ValueError("invalid monocular scale")
    return scale, r, truth.mean(0) - scale * r @ estimate.mean(0)


def compare(run):
    run = Path(run)
    out = run / "baseline-comparison"
    out.mkdir(exist_ok=True)
    camera_times = (
        np.loadtxt(run / "sensors/mav0/cam0/data.csv", delimiter=",", comments="#", usecols=0)
        * 1e-9
    )
    flight = json.loads((run / "flight-evaluation.json").read_text())
    offset = json.loads((run / "alignment.json").read_text())["clock_offset_us"] * 1e-6
    last_t = None
    takeoff = None
    complete = None
    for line in (run / "flight-events.jsonl").open():
        e = json.loads(line)
        if e["event"] == "LOCAL_POSITION_NED":
            last_t = e["time_boot_ms"] * 0.001 - offset
        if e["event"] == "takeoff_reached":
            takeoff = last_t
        if e["event"] == "complete":
            complete = last_t
    switch = flight["source_switch_fc_time_s"] - offset
    if takeoff is None or complete is None:
        raise ValueError("need a completed baseline flight")
    gt = np.loadtxt(run / "truth.csv", delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    cam_truth = gt[:, 1:4] + np.array(
        [rotate(np.r_[row[5:8], row[4]], np.array([0.12, 0, -0.05])) for row in gt]
    )
    imu = np.loadtxt(run / "imu-only/trajectory.csv", delimiter=",", skiprows=1)
    vo = np.atleast_2d(np.loadtxt(run / "camera-only/CameraTrajectory.txt"))
    vo[:, 0] *= 1e-9
    rows = list(csv.DictReader((run / "live-vio.csv").open()))
    vio = np.array(
        [
            [float(r["t_imu"]), *[float(r[k]) for k in ["x", "y", "z"]]]
            for r in rows
            if r["initialized"] == "1"
        ]
    )
    inputs = {
        "IMU only": (imu[:, :4], gt[:, 1:4], False),
        "Camera only": (vo[:, :4], cam_truth, True),
        "OpenVINS": (vio, gt[:, 1:4], False),
    }
    if (run / "noisy-replay/execution.json").exists():
        outcome = json.loads((run / "noisy-replay/execution.json").read_text())
        if outcome["exit_code"] != 0:
            raise ValueError("noisy replay failed")
        noisy_imu = np.loadtxt(
            run / "noisy-replay/imu-only/trajectory.csv", delimiter=",", skiprows=1
        )
        noisy_rows = list(csv.DictReader((run / "noisy-replay/live-vio.csv").open()))
        noisy_vio = np.array(
            [
                [float(row["t_imu"]), *[float(row[k]) for k in ["x", "y", "z"]]]
                for row in noisy_rows
                if row["initialized"] == "1"
            ]
        )
        inputs["IMU only, modeled noise"] = (noisy_imu[:, :4], gt[:, 1:4], False)
        inputs["OpenVINS, modeled noise"] = (noisy_vio, gt[:, 1:4], False)
    report = dict(
        scope="offline comparison; camera-only export is map-refined with loop closure disabled",
        fit_window_sim_s=[takeoff, switch],
        held_out_flight_window_sim_s=[switch, complete],
        estimators={},
    )
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(11, 8), layout="constrained")
    for label, (states, reference, scale_free) in inputs.items():
        states = states[np.r_[True, np.diff(states[:, 0]) > 0]]
        # Evaluate on camera cadence so the 1 kHz IMU does not dominate statistics.
        if label.startswith("IMU only"):
            times = (
                np.loadtxt(
                    run / "sensors/mav0/cam0/data.csv", delimiter=",", comments="#", usecols=0
                )
                * 1e-9
            )
            times = times[(times >= states[0, 0]) & (times <= states[-1, 0])]
            states = np.column_stack(
                [times, *[np.interp(times, states[:, 0], states[:, k]) for k in (1, 2, 3)]]
            )
        t = states[:, 0]
        idx = np.searchsorted(gt[:, 0], t)
        j = np.clip(idx, 1, len(gt) - 1)
        valid = (
            (idx > 0)
            & (idx < len(gt))
            & (gt[j, 0] - gt[j - 1, 0] < 0.02)
            & (t >= takeoff)
            & (t <= complete)
        )
        states = states[valid]
        t = states[:, 0]
        truth = np.column_stack([np.interp(t, gt[:, 0], reference[:, k]) for k in range(3)])
        fit = t < switch
        held = ~fit
        if min(fit.sum(), held.sum()) < 30:
            raise ValueError(label + ": insufficient fit or held-out coverage")
        if scale_free:
            scale, r, b = fit_similarity(states[fit, 1:4], truth[fit])
        else:
            r, b = rigid_fit(states[fit, 1:4], truth[fit])
            scale = 1.0
        aligned = scale * states[:, 1:4] @ r.T + b
        error = np.linalg.norm(aligned - truth, axis=1)
        expected = camera_times[(camera_times >= takeoff) & (camera_times <= complete)]
        near = np.searchsorted(t, expected)
        left = np.clip(near - 1, 0, len(t) - 1)
        right = np.clip(near, 0, len(t) - 1)
        covered = np.minimum(abs(expected - t[left]), abs(expected - t[right])) < 0.002
        report["estimators"][label] = dict(
            covered_camera_fraction=float(covered.mean()),
            uncovered_camera_frames=int((~covered).sum()),
            first_output_s=float(t[0]),
            last_output_s=float(t[-1]),
            scale=scale,
            scale_from_truth_for_evaluation_only=scale_free,
            tracked_point="camera center" if scale_free else "IMU origin",
            fit_samples=int(fit.sum()),
            held_out_samples=int(held.sum()),
            max_output_gap_s=float(np.diff(t).max()),
            fit_error=errors(error[fit]),
            held_out_error=errors(error[held]),
        )
        np.savetxt(
            out / (label.lower().replace(" ", "-") + ".csv"),
            np.column_stack([t, aligned, truth, error]),
            delimiter=",",
            header="sim_time_s,estimate_x,estimate_y,estimate_z,truth_x,truth_y,truth_z,error_m",
            comments="",
        )
        (line,) = axes[0].plot(t, error, label=label + (" (scale fitted)" if scale_free else ""))
        if label != "IMU only, modeled noise":
            axes[1].plot(aligned[:, 0], aligned[:, 1], label=label, color=line.get_color())
    flightmask = (gt[:, 0] >= takeoff) & (gt[:, 0] <= complete)
    axes[1].plot(
        gt[flightmask, 1], gt[flightmask, 2], color="black", linestyle="--", label="IMU truth"
    )
    axes[1].plot(
        cam_truth[flightmask, 0],
        cam_truth[flightmask, 1],
        color="gray",
        linestyle=":",
        label="Camera truth",
    )
    axes[0].axvline(switch, color="gray", linestyle="--", label="End of alignment fit")
    axes[0].set(
        xlabel="Simulation time (s)",
        ylabel="Position error (m)",
        yscale="symlog",
        title="Held-out comparison; no scale fit for IMU or VIO",
    )
    axes[0].set_yscale("symlog", linthresh=0.001)
    axes[0].set_ylim(bottom=0)
    axes[0].legend()
    axes[1].set(
        xlabel="World X (m)",
        ylabel="World Y (m)",
        title="Trajectory detail; drifting noisy IMU shown in error plot above",
    )
    axes[1].axis("equal")
    axes[1].legend()
    fig.savefig(out / "comparison.png", dpi=160)
    plt.close(fig)
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    compare(a.run)
