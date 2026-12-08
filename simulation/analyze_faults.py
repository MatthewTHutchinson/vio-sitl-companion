"""Evaluate replay faults with frozen pre-fault alignment and explicit coverage.

A filter may keep predicting after visual updates fail. Report its output error
and the production sender's freshness/support/covariance gate separately. This
is an offline replay audit, not evidence of aircraft recovery or safe control.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from evaluate_replay import errors, rigid_fit
from native_vio_adapter import convert_native


def sustained_recovery(times, healthy, start, seconds=0.5):
    """First start of a continuous healthy interval, not a single good frame."""
    candidate = None
    previous = None
    for t, good in zip(times, healthy):
        if t < start:
            continue
        if not good or (previous is not None and t - previous > 0.075):
            candidate = None
        if good:
            if candidate is None:
                candidate = t
            if t - candidate >= seconds - 1e-8:
                return float(candidate - start)
        previous = t
    return None


def max_bad_interval(times, healthy):
    start = None
    maximum = 0.0
    for t, good in zip(times, healthy):
        if not good and start is None:
            start = t
        if good and start is not None:
            maximum = max(maximum, t - start)
            start = None
    if start is not None:
        maximum = max(maximum, times[-1] - start + 0.05)
    return float(maximum)


def analyze(run):
    r = Path(run)
    base = r / "fault-replays"
    reference = json.loads((r / "baseline-comparison/summary.json").read_text())
    fit_start, fit_end = reference["fit_window_sim_s"]
    _, finish = reference["held_out_flight_window_sim_s"]
    gt = np.loadtxt(r / "truth.csv", delimiter=",", comments="#")
    gt[:, 0] *= 1e-9
    grid = (
        np.loadtxt(r / "sensors/mav0/cam0/data.csv", delimiter=",", comments="#", usecols=0) * 1e-9
    )
    grid = grid[(grid >= fit_start) & (grid <= finish)]
    alignment = json.loads((r / "alignment.json").read_text())
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(11, 8), layout="constrained")
    report = dict(
        scope="offline replay; same modeled noisy IMU; no live MAVLink or aircraft fault injection",
        alignment_window_s=[fit_start, fit_end],
        cases={},
    )
    for n, folder in enumerate(sorted(p for p in base.iterdir() if p.is_dir())):
        meta = json.loads((folder / "manifest.json").read_text())
        execution = json.loads((folder / "execution.json").read_text())
        if execution["exit_code"]:
            raise ValueError("failed replay: " + folder.name)
        all_rows = list(csv.DictReader((folder / "trajectory.csv").open()))
        rows = [
            row
            for row in all_rows
            if row["initialized"] == "1" and fit_start <= float(row["t_imu"]) <= finish
        ]
        times = np.array([float(row["t_imu"]) for row in rows])
        pos = np.array([[float(row[k]) for k in ["x", "y", "z"]] for row in rows])
        if np.any(np.diff(times) <= 0):
            raise ValueError("stale or unordered outputs")
        idx = np.searchsorted(gt[:, 0], times)
        safe = np.clip(idx, 1, len(gt) - 1)
        if np.any((idx == 0) | (idx == len(gt)) | (gt[safe, 0] - gt[safe - 1, 0] > 0.02)):
            raise ValueError("truth coverage gap")
        truth = np.column_stack([np.interp(times, gt[:, 0], gt[:, j]) for j in [1, 2, 3]])
        fit = times < fit_end
        rotation, translation = rigid_fit(pos[fit], truth[fit])
        error = np.linalg.norm(pos @ rotation.T + translation - truth, axis=1)
        state_healthy = []
        for row in rows:
            try:
                convert_native(row, alignment, float(row["t_imu"]))
                state_healthy.append(True)
            except (ValueError, KeyError):
                state_healthy.append(False)
        state_healthy = np.array(state_healthy)
        # Audit a live-like sensor watermark at original camera cadence. During
        # missing images, reuse the last estimate only until its freshness limit.
        latest = np.searchsorted(times, grid, side="right") - 1
        gate = []
        reasons = {}
        for current, index in zip(grid, latest):
            if index < 0:
                gate.append(False)
                continue
            try:
                convert_native(rows[index], alignment, current)
                gate.append(True)
            except (ValueError, KeyError) as e:
                gate.append(False)
                reasons[str(e)] = reasons.get(str(e), 0) + 1
        gate = np.array(gate)
        held = times >= fit_end
        end = meta["end_s"]
        after = (times >= end) & (times < min(end + 10, finish))
        recovery = (
            sustained_recovery(times, state_healthy & (error < 0.25), end) if meta["drop"] else None
        )
        case = dict(
            input_frames=meta["input_images"],
            delivered_frames=meta["delivered_images"],
            removed_frames=meta["removed_frames"],
            returned_states_in_flight=len(rows),
            max_state_gap_s=float(np.diff(times).max()),
            held_out_error=errors(error[held]),
            late_window_s=[end, min(end + 10, finish)],
            late_window_error=errors(error[after]) if after.any() else None,
            gate_acceptance_fraction=float(gate.mean()),
            gate_rejections=reasons,
            longest_gate_rejection_s=max_bad_interval(grid, gate),
            recovery_delay_s=recovery,
            recovery_confirmation_delay_s=None if recovery is None else recovery + 0.5,
            recovery_definition="0.5 s continuous supported/gated states with position error below 0.25 m after images return"
            if meta["drop"]
            else "not applicable: control or persistent clock error",
        )
        report["cases"][folder.name] = case
        plot_error = error.copy()
        plot_error[np.r_[False, np.diff(times) > 0.075]] = np.nan
        (line,) = axes[0].plot(times, plot_error, label=folder.name)
        axes[1].step(grid, n + 0.65 * gate, where="post", color=line.get_color(), label=folder.name)
        np.savetxt(
            folder / "state-errors.csv",
            np.column_stack([times, error, state_healthy]),
            delimiter=",",
            header="time_s,error_m,state_gate_pass",
            comments="",
        )
    axes[0].axvspan(70, 72, color="gray", alpha=0.15, label="2 s camera dropout")
    axes[0].axvline(65, color="gray", linestyle=":", label="Clock step begins")
    axes[0].set(
        xlabel="Simulation / reported state time (s)",
        ylabel="Position error (m)",
        title="Alignment frozen before faults; gaps are not filled",
    )
    axes[0].legend()
    axes[1].set(
        xlabel="Sensor-time watermark (s)",
        ylabel="Sender gate: low=rejected, high=accepted",
        yticks=list(range(len(report["cases"]))),
        yticklabels=list(report["cases"]),
    )
    (base / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    fig.savefig(base / "comparison.png", dpi=160)
    plt.close(fig)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    analyze(a.run)
