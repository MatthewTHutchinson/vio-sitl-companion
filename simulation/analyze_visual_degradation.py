"""Compare visual fault replays using a frozen pre-fault rigid alignment.

Report errors and runtime quality decisions separately: a plausible-looking
prediction can be wrong, and a rejected estimate can still have small error.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from evaluate_replay import errors, rigid_fit
from native_vio_adapter import convert_native
from simulation.analyze_faults import sustained_recovery
from tracking_health import TrackingHealth


def analyze(run):
    run = Path(run)
    truth = np.loadtxt(run / "truth.csv", delimiter=",", comments="#")
    truth[:, 0] *= 1e-9
    alignment = json.loads((run / "alignment.json").read_text())
    report = {}
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(10, 7), layout="constrained")
    for folder in sorted((run / "visual-degradation").iterdir()):
        if not folder.is_dir():
            continue
        if json.loads((folder / "execution.json").read_text())["exit_code"] != 0:
            raise ValueError("failed replay")
        rows = [
            r
            for r in csv.DictReader((folder / "trajectory.csv").open())
            if r["initialized"] == "1" and 46.7 <= float(r["t_imu"]) <= 100
        ]
        t = np.array([float(r["t_imu"]) for r in rows])
        p = np.array([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
        index = np.searchsorted(truth[:, 0], t)
        if np.any(index == 0) or np.any(index >= len(truth)):
            raise ValueError("truth would extrapolate")
        if np.any(truth[index, 0] - truth[index - 1, 0] > 0.02):
            raise ValueError("truth gap")
        gt = np.column_stack([np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2, 3)])
        fit = t < 63.3
        rotation, b = rigid_fit(p[fit], gt[fit])
        e = np.linalg.norm(p @ rotation.T + b - gt, axis=1)
        accepted = []
        reasons = {}
        latched_accepted = []
        health = TrackingHealth()
        loss_time = None
        for row in rows:
            try:
                convert_native(row, alignment, float(row["t_imu"]))
                accepted.append(True)
            except (ValueError, KeyError) as ex:
                accepted.append(False)
                reasons[str(ex)] = reasons.get(str(ex), 0) + 1
            try:
                health.convert(row, alignment, float(row["t_imu"]))
                latched_accepted.append(True)
            except (ValueError, KeyError):
                latched_accepted.append(False)
            if health.state == "lost" and loss_time is None:
                loss_time = float(row["t_imu"])
        accepted = np.array(accepted)
        fault = (t >= 80) & (t < 85)
        after = (t >= 85) & (t < 95)
        latched_accepted = np.array(latched_accepted)
        recovery = sustained_recovery(t, accepted & (e < 0.25), 85)
        report[folder.name] = dict(
            fault_error=errors(e[fault]),
            recovery_10s_error=errors(e[after]),
            accepted_fraction_during_fault=float(accepted[fault].mean()),
            rejections=reasons,
            inaccurate_but_accepted_rows=int(np.sum(accepted & (e >= 0.25))),
            latched_policy_inaccurate_but_accepted_rows=int(np.sum(latched_accepted & (e >= 0.25))),
            latched_policy_accepted_rows=int(latched_accepted.sum()),
            latched_policy_loss_time_s=loss_time,
            recovery_confirmation_s=None if recovery is None else recovery + 0.5,
            recovery_definition="0.5 s continuously gated states below 0.25 m error; truth used only for evaluation",
        )
        axes[0].plot(t, e, label=folder.name)
        axes[1].plot(t, accepted.astype(float), label=folder.name, alpha=0.7)
    for ax in axes:
        ax.axvspan(80, 85, color="gray", alpha=0.15)
        ax.legend()
    axes[0].set(
        ylabel="Position error (m)",
        title="Frozen alignment from 46.7–63.3 s; image faults at 80–85 s",
    )
    axes[1].set(xlabel="Simulation time (s)", ylabel="Quality gate accepts")
    out = run / "visual-degradation"
    fig.savefig(out / "comparison.png", dpi=160)
    plt.close(fig)
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run")
    a = p.parse_args()
    analyze(a.run)
